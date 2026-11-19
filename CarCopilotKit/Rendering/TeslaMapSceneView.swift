import SwiftUI
import MapKit
import SceneKit
import simd

/// Combines Apple Maps' realistic 3D view (`MKStandardMapConfiguration(elevationStyle: .realistic)`)
/// with a transparent, frame-synchronized SceneKit 3D layer that renders the user's Peugeot 3008,
/// the gyroscope-predicted trajectory ribbon, surrounding pedestrians, vehicles, bikes and 3D traffic signs.
///
/// Car-Centric SceneKit Coordinate Architecture:
/// - In SceneKit space, the ego Peugeot 3008 (`egoCarNode`) and the predicted path ribbon (`ribbonNode`)
///   sit at the origin `(0, 0, 0)` facing `-Z` (forward), and `cameraNode` sits directly behind the car at
///   `(0, heightUp, +horizontalBack)` with `yaw = 0` and `roll = 0` at all times!
/// - Surrounding actors are placed at their car-relative ground offsets `(rightMeters, 0, -forwardMeters)`.
/// - Because neither `cameraNode` nor `egoCarNode` rotates in 3D SceneKit space, turning the steering wheel
///   NEVER causes camera orbit lag, Euler pitch/roll cross-coupling, or rigid-body swinging of other cars/trucks.
struct TeslaMapSceneView: UIViewRepresentable {
    @ObservedObject var viewModel: CopilotViewModel

    func makeCoordinator() -> Coordinator {
        Coordinator(viewModel: viewModel)
    }

    func makeUIView(context: Context) -> UIView {
        let root = UIView(frame: .zero)
        root.backgroundColor = .black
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
        private var lastMapDistance: Double = -1
        private var lastMapPitch: Double = -1
        private var lastRibbonCurvature: Double = 1e9
        private var lastRibbonWarning: Bool = false

        init(viewModel: CopilotViewModel) {
            self.viewModel = viewModel
            super.init()
        }

        func setupViews(in container: UIView) {
            let config = MKStandardMapConfiguration(elevationStyle: .realistic, emphasisStyle: .muted)
            config.pointOfInterestFilter = .excludingAll
            config.showsTraffic = false
            mapView.preferredConfiguration = config
            mapView.showsBuildings = true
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
            ambient.intensity = 540
            ambient.temperature = 6200
            let ambientNode = SCNNode()
            ambientNode.light = ambient
            scene.rootNode.addChildNode(ambientNode)

            let sun = SCNLight()
            sun.type = .directional
            sun.intensity = 920
            sun.temperature = 5600
            let sunNode = SCNNode()
            sunNode.light = sun
            sunNode.eulerAngles = SCNVector3(-Float.pi / 3, Float.pi / 6, 0)
            scene.rootNode.addChildNode(sunNode)
        }

        private func configureCamera() {
            let cam = SCNCamera()
            cam.fieldOfView = 36
            cam.projectionDirection = .vertical
            cam.zNear = 0.5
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

            let egoENU = viewModel.egoPositionENU
            let heading = viewModel.egoHeading
            let headingDeg = (Angle.deg(heading).truncatingRemainder(dividingBy: 360) + 360)
                .truncatingRemainder(dividingBy: 360)

            let dist = viewModel.cameraDistanceMeters
            let pitch = viewModel.cameraPitchDegrees
            let lookAheadMeters = dist * 0.22
            let fwd = forwardENU(heading)
            let right = rightENU(heading)
            let lookAtENU = egoENU + fwd * lookAheadMeters

            let posDelta = simd_distance(lookAtENU, lastMapLookAtENU)
            var headDelta = abs(headingDeg - lastMapHeadingDeg)
            if headDelta > 180 { headDelta = 360 - headDelta }

            if posDelta > 0.10 || headDelta > 0.15 || dist != lastMapDistance || pitch != lastMapPitch {
                lastMapLookAtENU = lookAtENU
                lastMapHeadingDeg = headingDeg
                lastMapDistance = dist
                lastMapPitch = pitch

                let lookAtCoord = frame.toGeo(lookAtENU)
                mapView.camera = MKMapCamera(lookingAtCenter: lookAtCoord,
                                             fromDistance: dist,
                                             pitch: pitch,
                                             heading: headingDeg)
            }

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
            let bounds = mapView.bounds
            guard bounds.width > 10, bounds.height > 10 else { return }

            let probeMeters = 10.0
            let coordRight = frame.toGeo(egoENU + right * probeMeters)
            let coordFwd = frame.toGeo(egoENU + fwd * probeMeters)

            let p0 = mapView.convert(egoCoord, toPointTo: mapView)
            let pR = mapView.convert(coordRight, toPointTo: mapView)
            let pF = mapView.convert(coordFwd, toPointTo: mapView)

            let dxR = hypot(pR.x - p0.x, pR.y - p0.y)
            let dyF = hypot(pF.x - p0.x, pF.y - p0.y)
            let pxPerMeterX = max(2.5, Double(dxR) / probeMeters)
            let pxPerMeterY = max(0.6, Double(dyF) / probeMeters)

            let foreshortening = max(0.20, min(0.95, pxPerMeterY / pxPerMeterX))
            let elevationFromGround = asin(foreshortening)

            let vfovRad = Angle.rad(Double(cameraNode.camera?.fieldOfView ?? 36))
            let camDist = (Double(bounds.height) * 0.5) / (pxPerMeterX * tan(vfovRad * 0.5))

            let dyScreenPx = Double(p0.y - bounds.midY)
            let groundForwardOffset = dyScreenPx / max(1.0, pxPerMeterY)

            // In car-centric SceneKit space: ego car is at (0, 0, 0) facing -Z,
            // and the camera looks at (0, 0, -groundForwardOffset) from straight behind (+Z) with yaw=0, roll=0.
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

                // Project world ENU offset into car-centric coordinates (rightDist = +X, fwdDist = -Z)
                let relENU = actor.positionENU - egoENU
                let rightDist = simd_dot(relENU, right)
                let fwdDist = simd_dot(relENU, fwd)
                entry.node.position = SCNVector3(Float(rightDist), 0, Float(-fwdDist))
                entry.node.opacity = CGFloat(actor.opacity)

                if actor.kind.isRoadsideSign {
                    // Roadside signs face straight toward the driver (+Z in car-centric space)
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
