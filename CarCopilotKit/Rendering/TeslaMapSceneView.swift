import SwiftUI
import MapKit
import SceneKit
import simd

/// Combines ONLY Apple Maps' realistic 3D view (`MKStandardMapConfiguration(elevationStyle: .realistic, emphasisStyle: .default)`)
/// with a transparent, sub-pixel synchronized SceneKit 3D layer rendering the user's Peugeot 3008,
/// the gyroscope-predicted trajectory ribbon, surrounding pedestrians, vehicles, bikes, traffic lights and 3D traffic signs.
///
/// How close-up scale AND 1:1 ground lock are achieved simultaneously:
/// 1. `MKMapView` uses `emphasisStyle: .default` (which renders full-contrast road markings, lane lines, curbs
///    and 3D trees in Apple Maps, unlike `.muted` which dims road detail), `showsBuildings = false` (so oversized
///    extruded building blocks never dwarf the car), and `cameraZoomRange(minCenterCoordinateDistance: 10)`.
/// 2. To get a true close-up Tesla street-level view beyond MapKit's internal camera clamp, we apply a smooth
///    street-level zoom scale (`2.5x` in "Muy cerca", `2.0x` in "Tesla", `1.45x` in "Amplio") directly to `mapView`.
/// 3. `syncSceneCameraToMap` then projects ground points through `mapView.convert(_:toPointTo: scnView)` (which
///    automatically includes `mapView`'s transform!), locking the SceneKit camera to the EXACT same close-up
///    pixels-per-metre scale as Apple Maps on screen. As a result, the Peugeot 3008 is large and detailed, AND
///    world-anchored traffic lights and signs stay 100% glued to their exact spot on the Apple Maps road.
struct TeslaMapSceneView: UIViewRepresentable {
    @ObservedObject var viewModel: CopilotViewModel

    func makeCoordinator() -> Coordinator {
        Coordinator(viewModel: viewModel)
    }

    func makeUIView(context: Context) -> UIView {
        let root = UIView(frame: .zero)
        root.backgroundColor = .black
        root.clipsToBounds = true
        context.coordinator.setupViews(in: root)
        return root
    }

    func updateUIView(_ uiView: UIView, context: Context) {
        context.coordinator.viewModel = viewModel
    }

    final class Coordinator: NSObject, MKMapViewDelegate {
        var viewModel: CopilotViewModel
        let mapView = MKMapView(frame: .zero)
        let scnView = SCNView(frame: .zero)
        let scene = SCNScene()

        private let cameraNode = SCNNode()
        private let egoCarNode = ActorNodeFactory.makePeugeot3008Node()
        private let ribbonNode = SCNNode()
        private var actorNodes: [Int: (node: SCNNode, kind: ActorKind)] = [:]
        private var displayLink: CADisplayLink?

        private var lastMapLookAtENU = SIMD2<Double>(1e9, 1e9)
        private var lastMapHeadingDeg: Double = -999
        private var lastPreset: CopilotViewModel.CameraZoomPreset?
        private var lastRibbonCurvature: Double = 1e9
        private var lastRibbonWarning: Bool = false

        init(viewModel: CopilotViewModel) {
            self.viewModel = viewModel
            super.init()
        }

        func setupViews(in container: UIView) {
            // Full-detail realistic 3D Apple Maps configuration (.default emphasis preserves road lines & trees)
            let config = MKStandardMapConfiguration(elevationStyle: .realistic, emphasisStyle: .default)
            config.pointOfInterestFilter = .excludingAll
            config.showsTraffic = false
            mapView.preferredConfiguration = config
            // Hide oversized 3D extruded building boxes so they don't dwarf the car or hide the road
            mapView.showsBuildings = false
            mapView.cameraZoomRange = MKMapView.CameraZoomRange(
                minCenterCoordinateDistance: 10,
                maxCenterCoordinateDistance: 250
            )
            mapView.showsCompass = false
            mapView.showsScale = false
            mapView.isPitchEnabled = true
            mapView.isRotateEnabled = true
            mapView.isUserInteractionEnabled = false
            mapView.overrideUserInterfaceStyle = .dark
            mapView.delegate = self
            mapView.translatesAutoresizingMaskIntoConstraints = false
            container.addSubview(mapView)

            scnView.scene = scene
            scnView.backgroundColor = .clear
            scnView.isOpaque = false
            scnView.isUserInteractionEnabled = false
            scnView.antialiasingMode = .none
            scnView.rendersContinuously = false
            scnView.autoenablesDefaultLighting = false
            scnView.translatesAutoresizingMaskIntoConstraints = false
            container.addSubview(scnView)

            NSLayoutConstraint.activate([
                mapView.leadingAnchor.constraint(equalTo: container.leadingAnchor),
                mapView.trailingAnchor.constraint(equalTo: container.trailingAnchor),
                mapView.topAnchor.constraint(equalTo: container.topAnchor),
                mapView.bottomAnchor.constraint(equalTo: container.bottomAnchor),

                scnView.leadingAnchor.constraint(equalTo: container.leadingAnchor),
                scnView.trailingAnchor.constraint(equalTo: container.trailingAnchor),
                scnView.topAnchor.constraint(equalTo: container.topAnchor),
                scnView.bottomAnchor.constraint(equalTo: container.bottomAnchor)
            ])

            configureLighting()
            configureCamera()

            scene.rootNode.addChildNode(egoCarNode)
            scene.rootNode.addChildNode(ribbonNode)

            let link = CADisplayLink(target: self, selector: #selector(onFrame(_:)))
            link.preferredFrameRateRange = CAFrameRateRange(minimum: 30, maximum: 60, preferred: 60)
            link.add(to: .main, forMode: .common)
            self.displayLink = link
        }

        private func configureLighting() {
            let ambient = SCNLight()
            ambient.type = .ambient
            ambient.intensity = 580
            ambient.temperature = 6200
            let ambientNode = SCNNode()
            ambientNode.light = ambient
            scene.rootNode.addChildNode(ambientNode)

            let sun = SCNLight()
            sun.type = .directional
            sun.intensity = 980
            sun.temperature = 5600
            let sunNode = SCNNode()
            sunNode.light = sun
            sunNode.eulerAngles = SCNVector3(-Float.pi / 3, Float.pi / 6, 0)
            scene.rootNode.addChildNode(sunNode)
        }

        private func configureCamera() {
            let cam = SCNCamera()
            cam.fieldOfView = 38
            cam.projectionDirection = .vertical
            cam.zNear = 0.4
            cam.zFar = 350
            cameraNode.camera = cam
            scene.rootNode.addChildNode(cameraNode)
            scnView.pointOfView = cameraNode
        }

        @objc private func onFrame(_ link: CADisplayLink) {
            let dt = link.targetTimestamp - link.timestamp
            viewModel.tickFrame(dt: dt, timestamp: link.timestamp)

            guard let egoCoord = viewModel.egoCoordinate,
                  let frame = viewModel.localFrame else { return }

            let preset = viewModel.zoomPreset
            let zoomBoost: CGFloat
            switch preset {
            case .ultraClose: zoomBoost = 2.55
            case .tesla:      zoomBoost = 2.05
            case .overview:   zoomBoost = 1.45
            }

            if lastPreset != preset {
                mapView.transform = CGAffineTransform(scaleX: zoomBoost, y: zoomBoost)
            }

            let egoENU = viewModel.egoPositionENU
            let heading = viewModel.egoHeading
            let headingDeg = (Angle.deg(heading).truncatingRemainder(dividingBy: 360) + 360)
                .truncatingRemainder(dividingBy: 360)

            // Use pitch 64° and distance 24m so MapKit loads its highest-detail street-level 3D tiles
            let mapDist: Double = 24.0
            let mapPitch: CGFloat = 64.0
            let lookAheadMeters = 7.5
            let fwd = forwardENU(heading)
            let right = rightENU(heading)
            let lookAtENU = egoENU + fwd * lookAheadMeters

            let posDelta = simd_distance(lookAtENU, lastMapLookAtENU)
            var headDelta = abs(headingDeg - lastMapHeadingDeg)
            if headDelta > 180 { headDelta = 360 - headDelta }

            if posDelta > 0.06 || headDelta > 0.12 || lastPreset != preset {
                lastMapLookAtENU = lookAtENU
                lastMapHeadingDeg = headingDeg
                lastPreset = preset

                let lookAtCoord = frame.toGeo(lookAtENU)
                mapView.camera = MKMapCamera(lookingAtCenter: lookAtCoord,
                                             fromDistance: mapDist,
                                             pitch: mapPitch,
                                             heading: headingDeg)
            }

            // Lock SceneKit camera to the zoomed MKMapView projection in scnView coordinates
            syncSceneCameraToMap(egoCoord: egoCoord,
                                 egoENU: egoENU,
                                 fwd: fwd,
                                 right: right,
                                 frame: frame)

            // Rebuild local trajectory ribbon ONLY when steering curvature or obstacle warning changes
            let path = viewModel.predictedPath
            let hasWarning = (path.obstacleDistance != nil)
            if abs(path.curvature - lastRibbonCurvature) > 0.0004 || hasWarning != lastRibbonWarning || ribbonNode.geometry == nil {
                lastRibbonCurvature = path.curvature
                lastRibbonWarning = hasWarning
                ribbonNode.geometry = PathRibbonBuilder.buildLocalRibbonGeometry(
                    localPoints: path.localPoints,
                    hasObstacleWarning: hasWarning
                )
            }

            syncActorsCarCentric(egoENU: egoENU,
                                 egoHeading: heading,
                                 fwd: fwd,
                                 right: right,
                                 time: link.timestamp)
        }

        private func syncSceneCameraToMap(egoCoord: CLLocationCoordinate2D,
                                          egoENU: SIMD2<Double>,
                                          fwd: SIMD2<Double>,
                                          right: SIMD2<Double>,
                                          frame: LocalFrame) {
            let bounds = scnView.bounds
            guard bounds.width > 10, bounds.height > 10 else { return }

            let probeMeters = 10.0
            let coordRight = frame.toGeo(egoENU + right * probeMeters)
            let coordFwd = frame.toGeo(egoENU + fwd * probeMeters)

            // Convert to `scnView` so `mapView.transform` (the close-up street zoom) is included!
            let p0 = mapView.convert(egoCoord, toPointTo: scnView)
            let pR = mapView.convert(coordRight, toPointTo: scnView)
            let pF = mapView.convert(coordFwd, toPointTo: scnView)

            let dxR = hypot(pR.x - p0.x, pR.y - p0.y)
            let dyF = hypot(pF.x - p0.x, pF.y - p0.y)
            let pxPerMeterX = max(6.0, Double(dxR) / probeMeters)
            let pxPerMeterY = max(2.0, Double(dyF) / probeMeters)

            let foreshortening = max(0.22, min(0.92, pxPerMeterY / pxPerMeterX))
            let elevationFromGround = asin(foreshortening)

            let vfovRad = Angle.rad(Double(cameraNode.camera?.fieldOfView ?? 38))
            let camDist = (Double(bounds.height) * 0.5) / (pxPerMeterX * tan(vfovRad * 0.5))

            let dyScreenPx = Double(p0.y - bounds.midY)
            let groundForwardOffset = dyScreenPx / max(1.0, pxPerMeterY)

            let horizontalBack = camDist * cos(elevationFromGround)
            let heightUp = camDist * sin(elevationFromGround)

            cameraNode.position = SCNVector3(
                0,
                Float(heightUp),
                Float(-groundForwardOffset + horizontalBack)
            )
            cameraNode.eulerAngles = SCNVector3(-Float(elevationFromGround), 0, 0)
        }

        private func syncActorsCarCentric(egoENU: SIMD2<Double>,
                                          egoHeading: Double,
                                          fwd: SIMD2<Double>,
                                          right: SIMD2<Double>,
                                          time: TimeInterval) {
            var activeIDs = Set<Int>()
            for actor in viewModel.liveTrackedActors {
                activeIDs.insert(actor.id)
                let entry: (node: SCNNode, kind: ActorKind)
                if let existing = actorNodes[actor.id], existing.kind == actor.kind {
                    entry = existing
                } else {
                    actorNodes[actor.id]?.node.removeFromParentNode()
                    let newNode = ActorNodeFactory.makeNode(for: actor.kind)
                    scene.rootNode.addChildNode(newNode)
                    entry = (newNode, actor.kind)
                    actorNodes[actor.id] = entry
                }

                let relENU = actor.positionENU - egoENU
                let rightDist = simd_dot(relENU, right)
                let fwdDist = simd_dot(relENU, fwd)
                entry.node.position = SCNVector3(Float(rightDist), 0, Float(-fwdDist))
                entry.node.opacity = CGFloat(actor.opacity)

                if actor.kind.isRoadsideSign {
                    entry.node.eulerAngles = SCNVector3(0, 0, 0)
                } else {
                    let relHeading = Angle.wrapPi(actor.heading - egoHeading)
                    entry.node.eulerAngles = SCNVector3(0, Float(-relHeading), 0)
                }

                if actor.kind == .person {
                    ActorNodeFactory.updatePedestrianWalkPose(
                        node: entry.node,
                        speedMPS: actor.speedMPS,
                        time: time,
                        seed: actor.id
                    )
                }
            }

            if actorNodes.count > activeIDs.count {
                for (id, entry) in actorNodes where !activeIDs.contains(id) {
                    entry.node.removeFromParentNode()
                    actorNodes.removeValue(forKey: id)
                }
            }
        }
    }
}
