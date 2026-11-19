import Foundation
import SwiftUI
import CoreLocation
import CoreVideo
import AVFoundation
import UIKit
import simd

/// Central coordinator connecting sensors (Camera, CoreMotion 60 Hz, GPS), localization (MountCalibrator + PoseEKF),
/// perception (Core ML YOLO11n + Vision Sign OCR + Monocular 3D Projector + Multi-Object Tracker),
/// and the gyroscope-driven PathPredictor.
final class CopilotViewModel: ObservableObject, CameraServiceDelegate {
    enum DriveMode: String, CaseIterable {
        case realSensors = "Coche Real"
        case demo3D = "Demo 3D"
    }

    enum CameraZoomPreset: String, CaseIterable {
        case ultraClose = "Muy cerca"
        case tesla = "Tesla"
        case overview = "Amplio"

        var distanceMeters: Double {
            switch self {
            case .ultraClose: return 52
            case .tesla: return 68
            case .overview: return 96
            }
        }

        var pitchDegrees: Double {
            switch self {
            case .ultraClose: return 74
            case .tesla: return 71
            case .overview: return 65
            }
        }
    }

    // Published HUD state
    @Published var mode: DriveMode = .demo3D {
        didSet { onModeChanged() }
    }
    @Published var demoCity: DemoDriveSimulator.PresetCity = .madrid {
        didSet {
            demoSimulator.city = demoCity
            if mode == .demo3D {
                ekf.reset(origin: demoCity.origin, heading: demoCity.initialHeadingRad, speed: 11.5)
                tracker.reset()
            }
        }
    }
    @Published var zoomPreset: CameraZoomPreset = .tesla
    @Published var showCameraPiP: Bool = true
    @Published var speedKMH: Int = 0
    @Published var activeSpeedLimitKMH: Int = 50
    @Published var steeringWheelDegrees: Double = 0
    @Published var trackedActors: [TrackedActor] = []
    @Published var latestCameraDetections: [CameraDetection] = []
    @Published var isMountCalibrated: Bool = false
    @Published var usingNeuralEngineYOLO: Bool = false
    @Published var obstacleWarningMeters: Double?

    // Services & estimators
    let cameraService = CameraService()
    private let motionService = MotionService()
    private let locationService = LocationService()
    let calibrator = MountCalibrator()
    let ekf = PoseEKF()
    private let detector = ObjectDetector()
    private let signRecognizer = SignRecognizer()
    private var projector = MonocularProjector()
    private let tracker = ActorTracker()
    private let pathPredictor = PathPredictor()
    private let demoSimulator = DemoDriveSimulator()

    // Dedicated perception queue + atomic busy flag so we never backlog frames
    private let perceptionQueue = DispatchQueue(label: "carcopilot.perception", qos: .userInitiated)
    private let isDetecting = LockedBox(false)
    private var frameCounter: Int = 0
    private var lastPerceptionTime: TimeInterval = 0
    private var lastMotionTimestamp: TimeInterval?
    private let latestGyroYawRate = LockedBox<Double>(0)
    private let pending3DDetections = LockedBox<[(det: CameraDetection, posENU: SIMD2<Double>)]?>(nil)
    private let pendingSpeedLimit = LockedBox<Int?>(nil)

    private(set) var predictedPath = PredictedPath(
        localPoints: [],
        worldPoints: [],
        curvature: 0,
        roadWheelAngle: 0,
        steeringWheelDegrees: 0,
        obstacleDistance: nil
    )

    var egoCoordinate: CLLocationCoordinate2D? { ekf.coordinate }
    var egoPositionENU: SIMD2<Double> { ekf.positionENU }
    var egoHeading: Double { ekf.heading }
    var localFrame: LocalFrame? { ekf.frame }
    var cameraDistanceMeters: Double { zoomPreset.distanceMeters }
    var cameraPitchDegrees: Double { zoomPreset.pitchDegrees }

    init() {
        UIApplication.shared.isIdleTimerDisabled = true
        usingNeuralEngineYOLO = detector.isUsingNeuralEngineYOLO
        cameraService.delegate = self

        // Start in Demo 3D if running on Simulator or until the user taps "Coche Real"
        ekf.reset(origin: demoCity.origin, heading: demoCity.initialHeadingRad, speed: 11.5)
        bindSensors()
    }

    func start() {
        motionService.start()
        locationService.start()
        cameraService.start()
    }

    func calibrateMount() {
        calibrator.calibrateNow()
        isMountCalibrated = true
    }

    private func onModeChanged() {
        tracker.reset()
        if mode == .demo3D {
            ekf.reset(origin: demoCity.origin, heading: demoCity.initialHeadingRad, speed: 11.5)
        }
    }

    private func bindSensors() {
        motionService.onSample = { [weak self] timestamp, gravity, rotationRate, userAccel in
            guard let self = self else { return }
            let (yawRateCW, forwardAccel) = self.calibrator.ingestDeviceMotion(
                gravity: gravity,
                rotationRate: rotationRate,
                userAcceleration: userAccel
            )
            self.latestGyroYawRate.value = yawRateCW

            if self.mode == .realSensors {
                let dt = self.lastMotionTimestamp.map { timestamp - $0 } ?? (1.0 / 60.0)
                self.lastMotionTimestamp = timestamp
                DispatchQueue.main.async {
                    self.ekf.predict(dt: dt, measuredYawRateCW: yawRateCW, forwardAccel: forwardAccel)
                    self.isMountCalibrated = self.calibrator.isCalibrated
                }
            } else {
                DispatchQueue.main.async {
                    self.isMountCalibrated = self.calibrator.isCalibrated
                }
            }
        }

        locationService.onLocation = { [weak self] loc in
            guard let self = self else { return }
            DispatchQueue.main.async {
                if self.mode == .realSensors {
                    self.ekf.updateGPS(
                        coordinate: loc.coordinate,
                        horizontalAccuracy: loc.horizontalAccuracy,
                        speedMPS: loc.speed >= 0 ? loc.speed : nil,
                        courseDeg: loc.course >= 0 ? loc.course : nil
                    )
                }
            }
        }
    }

    /// Called at 60 Hz by the `CADisplayLink` in `TeslaMapSceneView`.
    func tickFrame(dt: TimeInterval) {
        let clampedDt = max(1.0 / 120.0, min(0.1, dt))

        if mode == .demo3D {
            let (demoDets, limit) = demoSimulator.step(
                dt: clampedDt,
                liveGyroYawRate: latestGyroYawRate.value,
                ekf: ekf
            )
            tracker.coast(dt: clampedDt)
            tracker.update(detections: demoDets, egoHeading: ekf.heading, dt: clampedDt)
            activeSpeedLimitKMH = limit
            latestCameraDetections = demoDets.map(\.det)
        } else {
            tracker.coast(dt: clampedDt)
            if let batch = pending3DDetections.value {
                pending3DDetections.value = nil
                tracker.update(detections: batch, egoHeading: ekf.heading, dt: clampedDt)
                latestCameraDetections = batch.map(\.det)
            }
            if let newLimit = pendingSpeedLimit.value {
                pendingSpeedLimit.value = nil
                activeSpeedLimitKMH = newLimit
            }
        }

        trackedActors = tracker.tracks
        predictedPath = pathPredictor.predict(
            egoPosENU: ekf.positionENU,
            egoHeading: ekf.heading,
            speedMPS: ekf.speed,
            yawRateCW: ekf.yawRate,
            actors: trackedActors
        )

        speedKMH = Int(round(ekf.speed * 3.6))
        steeringWheelDegrees = predictedPath.steeringWheelDegrees
        obstacleWarningMeters = predictedPath.obstacleDistance
    }

    // MARK: - CameraServiceDelegate (30 fps -> Neural Engine perception)

    func cameraService(_ service: CameraService,
                       didOutput pixelBuffer: CVPixelBuffer,
                       intrinsics: simd_float3x3?,
                       timestamp: TimeInterval) {
        guard !isDetecting.value else { return }

        // Thermal protection on sunny windshield drives
        let minInterval: TimeInterval
        switch ProcessInfo.processInfo.thermalState {
        case .nominal, .fair: minInterval = 1.0 / 20.0
        case .serious: minInterval = 1.0 / 10.0
        case .critical: minInterval = 1.0 / 5.0
        @unknown default: minInterval = 1.0 / 15.0
        }
        guard timestamp - lastPerceptionTime >= minInterval else { return }
        lastPerceptionTime = timestamp
        isDetecting.value = true

        if let k = intrinsics {
            projector.updateFromIntrinsics(
                k,
                width: CVPixelBufferGetWidth(pixelBuffer),
                height: CVPixelBufferGetHeight(pixelBuffer)
            )
        }

        let egoENU = ekf.positionENU
        let egoHead = ekf.heading
        let camH = calibrator.cameraHeight
        let camPitch = calibrator.cameraPitch
        let camRoll = calibrator.cameraRoll
        let camYaw = calibrator.cameraYawOffset
        let proj = projector
        frameCounter += 1
        let runSignOCRThisFrame = (frameCounter % 4 == 0)

        perceptionQueue.async { [weak self] in
            guard let self = self else { return }
            defer { self.isDetecting.value = false }

            var rawDets = self.detector.detect(pixelBuffer: pixelBuffer, orientation: .right)
            if runSignOCRThisFrame {
                let signs = self.signRecognizer.recognizeSigns(pixelBuffer: pixelBuffer, orientation: .right)
                rawDets.append(contentsOf: signs)
                for s in signs {
                    if case .speedLimit(let v) = s.kind {
                        self.pendingSpeedLimit.value = v
                    }
                }
            }

            let fwd = forwardENU(egoHead)
            let right = rightENU(egoHead)
            var projected: [(det: CameraDetection, posENU: SIMD2<Double>)] = []
            projected.reserveCapacity(rawDets.count)

            for det in rawDets {
                guard let localCar = proj.projectToCarFrame(
                    box: det.normalizedTopLeftBox,
                    kind: det.kind,
                    cameraHeight: camH,
                    cameraPitch: camPitch,
                    cameraRoll: camRoll,
                    cameraYawOffset: camYaw
                ) else { continue }
                let worldPos = egoENU + right * localCar.x + fwd * localCar.y
                projected.append((det, worldPos))
            }

            self.pending3DDetections.value = projected
        }
    }
}
