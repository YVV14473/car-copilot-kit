import SwiftUI
import MapKit
import SceneKit
import simd

/// Combines Apple Maps' realistic 3D view (`MKStandardMapConfiguration(elevationStyle: .realistic)`)
/// with a transparent, frame-synchronized SceneKit 3D layer that renders the user's Peugeot 3008,
/// the gyroscope-predicted trajectory ribbon, surrounding pedestrians, vehicles, bikes and 3D traffic signs.
///
/// Camera synchronization method:
/// Every display refresh (60 Hz), we project the ego coordinate and two 10 m tangent points
/// (`+10 m forward`, `+10 m right`) through `MKMapView.convert(_:toPointTo:)`. That gives the exact
/// screen position, pixels-per-metre scale, heading and pitch foreshortening that MapKit is currently
/// rendering on screen, and locks the SceneKit camera to match it sub-pixel.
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
        private var ribbonNode = SCNNode()
        private var actorNodes: [Int: (node: SCNNode, kind: ActorKind)] = [:]
        private var displayLink: CADisplayLink?

        init(viewModel: CopilotViewModel) {
            self.viewModel = viewModel
            super.init()
        }

        func setupViews(in container: UIView) {
            // 1) Realistic 3D Apple Maps configuration (trees, lane detail, 3D buildings)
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

            // 2) Transparent SceneKit overlay
            scnView.scene = scene
            scnView.backgroundColor = .clear
            scnView.isOpaque = false
            scnView.isUserInteractionEnabled = false
            scnView.antialiasingMode = .multisampling4X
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
            ambient.intensity = 520
            ambient.temperature = 6200
            let ambientNode = SCNNode()
            ambientNode.light = ambient
            scene.rootNode.addChildNode(ambientNode)

            let sun = SCNLight()
            sun.type = .directional
            sun.intensity = 950
            sun.temperature = 5600
            let sunNode = SCNNode()
            sunNode.light = sun
            sunNode.eulerAngles = SCNVector3(-Float.pi / 3, Float.pi / 5, 0)
            scene.rootNode.addChildNode(sunNode)
        }

        private func configureCamera() {
            let cam = SCNCamera()
            cam.fieldOfView = 36
            cam.projectionDirection = .vertical
            cam.zNear = 0.5
            cam.zFar = 450
            cameraNode.camera = cam
            scene.rootNode.addChildNode(cameraNode)
            scnView.pointOfView = cameraNode
        }

        @objc private func onFrame(_ link: CADisplayLink) {
            viewModel.tickFrame(dt: link.targetTimestamp - link.timestamp)

            guard let egoCoord = viewModel.egoCoordinate,
                  let frame = viewModel.localFrame else { return }

            let egoENU = viewModel.egoPositionENU
            let heading = viewModel.egoHeading
            let headingDeg = (Angle.deg(heading).truncatingRemainder(dividingBy: 360) + 360)
                .truncatingRemainder(dividingBy: 360)

            // Place the map camera look-at point slightly ahead of the car so the Peugeot 3008 sits
            // in the lower third of the view and we see 45 m of detailed 3D road ahead (Tesla style).
            let lookAheadMeters = viewModel.cameraDistanceMeters * 0.22
            let fwd = forwardENU(heading)
            let right = rightENU(heading)
            let lookAtCoord = frame.toGeo(egoENU + fwd * lookAheadMeters)

            let mapCam = MKMapCamera(lookingAtCenter: lookAtCoord,
                                     fromDistance: viewModel.cameraDistanceMeters,
                                     pitch: viewModel.cameraPitchDegrees,
                                     heading: headingDeg)
            mapView.camera = mapCam

            // Synchronize SceneKit camera with MKMapView's actual ground projection via convert(_:toPointTo:)
            syncSceneCameraToMap(egoCoord: egoCoord,
                                 egoENU: egoENU,
                                 heading: heading,
                                 fwd: fwd,
                                 right: right,
                                 frame: frame)

            // Ego car sits at SceneKit origin (0, 0, 0), oriented along `heading`
            egoCarNode.eulerAngles = SCNVector3(0, Float(-heading), 0)

            // Rebuild predicted path ribbon
            ribbonNode.removeFromParentNode()
            ribbonNode = PathRibbonBuilder.buildRibbonNode(
                worldPoints: viewModel.predictedPath.worldPoints,
                egoOriginENU: egoENU,
                hasObstacleWarning: viewModel.predictedPath.obstacleDistance != nil
            )
            scene.rootNode.addChildNode(ribbonNode)

            // Sync all tracked 3D actors relative to egoPositionENU
            syncActors(egoENU: egoENU, time: link.timestamp)
        }

        private func syncSceneCameraToMap(egoCoord: CLLocationCoordinate2D,
                                          egoENU: SIMD2<Double>,
                                          heading: Double,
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

            // Effective ground foreshortening = cos(elevation above ground)
            // When pitch = 70 deg from zenith, elevation above ground = 20 deg -> sin(20 deg) ≈ 0.34
            let foreshortening = max(0.20, min(0.95, pxPerMeterY / pxPerMeterX))
            let elevationFromGround = asin(foreshortening) // radians above road plane

            let vfovRad = Angle.rad(Double(cameraNode.camera?.fieldOfView ?? 36))
            let camDist = (Double(bounds.height) * 0.5) / (pxPerMeterX * tan(vfovRad * 0.5))

            // Screen offset of ego car from view centre (in metres along ground forward direction)
            let dyScreenPx = Double(p0.y - bounds.midY)
            let groundForwardOffset = dyScreenPx / max(1.0, pxPerMeterY)

            // Place SceneKit camera behind the look-at point along (-fwd) and elevated by `elevationFromGround`
            let lookAtScene = SIMD3<Double>(
                fwd.x * groundForwardOffset,
                0,
                -fwd.y * groundForwardOffset
            )
            let horizontalBack = camDist * cos(elevationFromGround)
            let heightUp = camDist * sin(elevationFromGround)

            let camPos = SIMD3<Double>(
                lookAtScene.x - fwd.x * horizontalBack,
                heightUp,
                lookAtScene.z - (-fwd.y) * horizontalBack
            )

            cameraNode.position = SCNVector3(Float(camPos.x), Float(camPos.y), Float(camPos.z))
            // Pitch down by `elevationFromGround` and yaw to match car heading
            cameraNode.eulerAngles = SCNVector3(-Float(elevationFromGround), Float(-heading), 0)
        }

        private func syncActors(egoENU: SIMD2<Double>, time: TimeInterval) {
            var activeIDs = Set<Int>()
            for actor in viewModel.trackedActors {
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
                entry.node.position = SCNVector3(Float(relENU.x), 0, Float(-relENU.y))
                entry.node.opacity = CGFloat(actor.opacity)

                if actor.kind.isRoadsideSign {
                    // Signs face toward the oncoming driver
                    entry.node.eulerAngles = SCNVector3(0, Float(-viewModel.egoHeading), 0)
                } else {
                    entry.node.eulerAngles = SCNVector3(0, Float(-actor.heading), 0)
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

            for (id, entry) in actorNodes where !activeIDs.contains(id) {
                entry.node.removeFromParentNode()
                actorNodes.removeValue(forKey: id)
            }
        }
    }
}
