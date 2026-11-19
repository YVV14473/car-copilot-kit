import SwiftUI
import MapKit
import SceneKit
import simd

/// Combines Apple Maps' realistic 3D view (`MKStandardMapConfiguration(elevationStyle: .realistic)`)
/// with a transparent, close-up Tesla-style SceneKit 3D chase camera rendering the Peugeot 3008,
/// the gyroscope-predicted trajectory ribbon, surrounding pedestrians, vehicles, bikes and 3D traffic signs.
///
/// Why the SceneKit chase camera uses true metric chase distance (12–21 m behind the Peugeot 3008):
/// - `MKMapView` internally clamps its 3D pitched camera to >= 140 m altitude when 3D buildings are active.
/// - Tying the SceneKit camera distance to MapKit's clamped 140 m altitude made the 4.45 m Peugeot 3008
///   appear tiny (~25 px) next to 40 m tall apartment buildings.
/// - By positioning the SceneKit chase camera at a true close-up Tesla cockpit distance (12.5 m / 15.5 m / 21 m
///   behind the car at 1:1 metric scale where 1 SceneKit unit = 1 real metre) and setting `MKMapView`'s
///   `cameraZoomRange` to allow maximum street zoom (with 3D building extrusions optional), the Peugeot 3008
///   and all nearby actors/signs are rendered up-close and detailed.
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
        context.coordinator.updateBuildingVisibility()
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
            mapView.cameraZoomRange = MKMapView.CameraZoomRange(
                minCenterCoordinateDistance: 12,
                maxCenterCoordinateDistance: 500
            )
            mapView.showsBuildings = viewModel.show3DBuildings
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

        func updateBuildingVisibility() {
            if mapView.showsBuildings != viewModel.show3DBuildings {
                mapView.showsBuildings = viewModel.show3DBuildings
            }
        }

        private func configureLighting() {
            let ambient = SCNLight()
            ambient.type = .ambient
            ambient.intensity = 560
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
            sunNode.eulerAngles = SCNVector3(-Float.pi / 3, Float.pi / 6, 0)
            scene.rootNode.addChildNode(sunNode)
        }

        private func configureCamera() {
            let cam = SCNCamera()
            cam.fieldOfView = 40
            cam.projectionDirection = .vertical
            cam.zNear = 0.4
            cam.zFar = 250
            cameraNode.camera = cam
            scene.rootNode.addChildNode(cameraNode)
            scnView.pointOfView = cameraNode
        }

        @objc private func onFrame(_ link: CADisplayLink) {
            let dt = link.targetTimestamp - link.timestamp
            viewModel.tickFrame(dt: dt, timestamp: link.timestamp)

            guard let frame = viewModel.localFrame else { return }

            let egoENU = viewModel.egoPositionENU
            let heading = viewModel.egoHeading
            let headingDeg = (Angle.deg(heading).truncatingRemainder(dividingBy: 360) + 360)
                .truncatingRemainder(dividingBy: 360)

            let mapDist = viewModel.cameraDistanceMeters
            let mapPitch = viewModel.cameraPitchDegrees
            let lookAheadMeters = viewModel.sceneLookAheadMeters
            let fwd = forwardENU(heading)
            let right = rightENU(heading)
            let lookAtENU = egoENU + fwd * lookAheadMeters

            let posDelta = simd_distance(lookAtENU, lastMapLookAtENU)
            var headDelta = abs(headingDeg - lastMapHeadingDeg)
            if headDelta > 180 { headDelta = 360 - headDelta }

            if posDelta > 0.10 || headDelta > 0.15 || mapDist != lastMapDistance || mapPitch != lastMapPitch {
                lastMapLookAtENU = lookAtENU
                lastMapHeadingDeg = headingDeg
                lastMapDistance = mapDist
                lastMapPitch = mapPitch

                let lookAtCoord = frame.toGeo(lookAtENU)
                mapView.camera = MKMapCamera(lookingAtCenter: lookAtCoord,
                                             fromDistance: mapDist,
                                             pitch: mapPitch,
                                             heading: headingDeg)
            }

            // Position the SceneKit chase camera at a true close-up Tesla perspective behind the Peugeot 3008.
            // Because egoCarNode is at (0, 0, 0) facing -Z, placing the camera at (0, chaseHeight, +chaseBack)
            // looking at (0, 0.55, -lookAhead) keeps the Peugeot 3008 large and detailed in the lower third
            // of the screen, with yaw = 0 and roll = 0 at all times.
            let chaseBack = Float(viewModel.sceneChaseBackMeters)
            let chaseHeight = Float(viewModel.sceneChaseHeightMeters)
            let lookAhead = Float(lookAheadMeters)
            cameraNode.position = SCNVector3(0, chaseHeight, chaseBack)
            let dz = chaseBack + lookAhead
            let dy = chaseHeight - 0.55
            let pitchDownRad = atan2(dy, dz)
            cameraNode.eulerAngles = SCNVector3(-pitchDownRad, 0, 0)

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
                    // Roadside signs & traffic lights face straight toward the oncoming driver (+Z)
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
