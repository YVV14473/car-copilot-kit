import SwiftUI
import MapKit
import SceneKit
import simd

/// Combines Apple Maps' 3D view with a close-up, high-detail Tesla-FSD 3D SceneKit layer
/// rendering the user's Peugeot 3008, the detailed multi-lane road corridor, the gyroscope-predicted
/// trajectory ribbon, surrounding pedestrians, vehicles, bikes, traffic lights and 3D traffic signs.
///
/// Key fixes for scale & visual clarity:
/// 1. The SceneKit chase camera sits at TRUE Tesla FSD close-up distance (`11.0 m` in "Muy cerca",
///    `14.0 m` in "Tesla", `20.0 m` in "Amplio") directly behind the Peugeot 3008 (`4.45 × 1.84 m`),
///    so the car and surrounding vehicles/pedestrians are rendered large and detailed (~115 pt wide)
///    instead of being shrunk to a tiny speck by MapKit's ~90 m altitude clamp.
/// 2. `mapView.showsBuildings` is disabled by default (toggleable) so Apple Maps' oversized extruded
///    grey building blocks never obscure the road or dwarf the Peugeot 3008.
/// 3. `DetailedRoadNode` renders crisp 3D lane dashes, road edges, curbs and roadside trees at 1:1
///    ground scale (`distanceTraveledMeters`), so even in cities without Apple's "Detailed City Experience"
///    the road has full close-up Tesla detail.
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
        private let detailedRoadNode = DetailedRoadNode()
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
            // Disable oversized 3D building extrusion blocks so they don't dwarf the close-up car
            mapView.showsBuildings = false
            mapView.cameraZoomRange = MKMapView.CameraZoomRange(
                minCenterCoordinateDistance: 12,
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

            scene.rootNode.addChildNode(detailedRoadNode)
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
            cam.fieldOfView = 42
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

            // Update close-up SceneKit chase camera according to user's zoom preset (11m / 14m / 20m)
            updateCloseUpSceneCamera(preset: viewModel.zoomPreset)

            // Scroll high-detail 3D road dashes & trees by exact physical distance traveled
            detailedRoadNode.update(distanceTraveled: viewModel.distanceTraveledMeters)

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

            guard let frame = viewModel.localFrame else { return }

            let egoENU = viewModel.egoPositionENU
            let heading = viewModel.egoHeading
            let headingDeg = (Angle.deg(heading).truncatingRemainder(dividingBy: 360) + 360)
                .truncatingRemainder(dividingBy: 360)

            let mapDist = viewModel.cameraDistanceMeters
            let mapPitch = viewModel.cameraPitchDegrees
            let lookAheadMeters = mapDist * 0.24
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

            syncActorsCarCentric(egoENU: egoENU,
                                 egoHeading: heading,
                                 fwd: fwd,
                                 right: right,
                                 time: link.timestamp)
        }

        /// Positions the SceneKit camera at true Tesla FSD close-up chase distance behind the Peugeot 3008
        /// so the car (4.45 m × 1.84 m) and surrounding actors are large, crisp and properly proportioned.
        private func updateCloseUpSceneCamera(preset: CopilotViewModel.CameraZoomPreset) {
            let chaseBackMeters: Float
            let chaseHeightMeters: Float
            let pitchDownDeg: Float

            switch preset {
            case .ultraClose:
                chaseBackMeters = 8.2
                chaseHeightMeters = 3.2
                pitchDownDeg = 16.5
            case .tesla:
                chaseBackMeters = 10.6
                chaseHeightMeters = 4.1
                pitchDownDeg = 18.0
            case .overview:
                chaseBackMeters = 15.5
                chaseHeightMeters = 5.8
                pitchDownDeg = 20.5
            }

            cameraNode.position = SCNVector3(0, chaseHeightMeters, chaseBackMeters)
            cameraNode.eulerAngles = SCNVector3(-Float(Angle.rad(Double(pitchDownDeg))), 0, 0)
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
