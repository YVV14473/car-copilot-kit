import Foundation
import SwiftUI
import CoreLocation
import CoreVideo
import AVFoundation
import ImageIO
import UIKit
import simd

/// Snapshot of ego pose + camera calibration shared safely with the background perception queue.
private struct EgoPerceptionSnapshot {
    let isInitialized: Bool
    let egoENU: SIMD2<Double>
    let egoHeading: Double
    let cameraHeight: Double
    let cameraPitch: Double
    let cameraRoll: Double
    let cameraYawOffset: Double
    let visionOrientation: CGImagePropertyOrientation
}

/// Central coordinator connecting real sensors (Camera, CoreMotion 60 Hz, GPS + Compass),
/// localization (MountCalibrator + PoseEKF), perception (Core ML YOLO11n + Vision Sign OCR +
/// Monocular 3D Projector + Multi-Object Tracker), and the gyroscope-driven PathPredictor.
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
            case .ultraClose: return 48
            case .tesla: return 65
            case .overview: return 92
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

    // MARK: - Throttled @Published HUD properties (updated at 8 Hz max to avoid SwiftUI 60 Hz re-renders)

    @Published var mode: DriveMode = .realSensors {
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
    @Published var hudObjectCount: Int = 0
    @Published var latestCameraDetections: [CameraDetection] = []
    @Published var isMountCalibrated: Bool = false
    @Published var usingNeuralEngineYOLO: Bool = false
    @Published var obstacleWarningMeters: Double?
    @Published var hasRealGPSFix: Bool = false
    @Published var gpsAccuracyMeters: Int = 0

    // MARK: - Non-published 60 Hz render state (read directly by TeslaMapSceneView CADisplayLink)

    private(set) var liveTrackedActors: [TrackedActor] = []
    private(set) var predictedPath = PredictedPath(
        localPoints: [],
        worldPoints: [],
        curvature: 0,
        roadWheelAngle: 0,
        steeringWheelDegrees: 0,
        obstacleDistance: nil
    )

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

    private let perceptionQueue = DispatchQueue(label: "carcopilot.perception", qos: .userInitiated)
    private let isDetecting = LockedBox(false)
    private let perceptionSnapshot = LockedBox(EgoPerceptionSnapshot(
        isInitialized: false,
        egoENU: .zero,
        egoHeading: 0,
        cameraHeight: 1.32,
        cameraPitch: Angle.rad(-6),
        cameraRoll: 0,
        cameraYawOffset: 0,
        visionOrientation: .right
    ))
    private var frameCounter: Int = 0
    private var lastPerceptionTime: TimeInterval = 0
    private var lastMotionTimestamp: TimeInterval?
    private var lastHUDPublishTime: TimeInterval = 0
    private var lastRealLocation: CLLocation?
    private var lastRealCompassHeading: Double?
    private let latestGyroYawRate = LockedBox<Double>(0)
    private let pending3DDetections = LockedBox<[(det: CameraDetection, posENU: SIMD2<Double>)]?>(nil)
    private let pending2DDetections = LockedBox<[CameraDetection]?>(nil)
    private let pendingSpeedLimit = LockedBox<Int?>(nil)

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
        // Start clean in real sensor mode (waiting for real GPS fix)
        ekf.clear()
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
        liveTrackedActors = []
        latestCameraDetections = []
        pending3DDetections.value = nil
        pending2DDetections.value = nil

        if mode == .demo3D {
            ekf.reset(origin: demoCity.origin, heading: demoCity.initialHeadingRad, speed: 11.5)
        } else {
            ekf.clear()
            if let loc = lastRealLocation {
                let headingRad = lastRealCompassHeading.map { Angle.rad($0) }
                    ?? (loc.course >= 0 ? Angle.rad(loc.course) : 0)
                ekf.reset(origin: loc.coordinate,
                          heading: headingRad,
                          speed: max(0, loc.speed))
                hasRealGPSFix = true
            } else {
                hasRealGPSFix = false
            }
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
            let visionOrient = CameraService.visionOrientation(forGravity: gravity)

            let dt = self.lastMotionTimestamp.map { timestamp - $0 } ?? (1.0 / 60.0)
            self.lastMotionTimestamp = timestamp

            DispatchQueue.main.async {
                self.locationService.updateHeadingOrientation(forGravity: gravity)
                if self.mode == .realSensors {
                    self.ekf.predict(dt: dt, measuredYawRateCW: yawRateCW, forwardAccel: forwardAccel)
                }
                self.perceptionSnapshot.value = EgoPerceptionSnapshot(
                    isInitialized: self.ekf.isInitialized,
                    egoENU: self.ekf.positionENU,
                    egoHeading: self.ekf.heading,
                    cameraHeight: self.calibrator.cameraHeight,
                    cameraPitch: self.calibrator.cameraPitch,
                    cameraRoll: self.calibrator.cameraRoll,
                    cameraYawOffset: self.calibrator.cameraYawOffset,
                    visionOrientation: visionOrient
                )
            }
        }

        locationService.onLocation = { [weak self] loc in
            guard let self = self else { return }
            DispatchQueue.main.async {
                self.lastRealLocation = loc
                self.gpsAccuracyMeters = Int(round(loc.horizontalAccuracy))
                if self.mode == .realSensors {
                    self.ekf.updateGPS(
                        coordinate: loc.coordinate,
                        horizontalAccuracy: loc.horizontalAccuracy,
                        speedMPS: loc.speed >= 0 ? loc.speed : nil,
                        courseDeg: loc.course >= 0 ? loc.course : self.lastRealCompassHeading
                    )
                    self.hasRealGPSFix = self.ekf.isInitialized
                }
            }
        }

        locationService.onHeading = { [weak self] headingObj in
            guard let self = self else { return }
            let deg = headingObj.trueHeading >= 0 ? headingObj.trueHeading : headingObj.magneticHeading
            guard deg >= 0 else { return }
            DispatchQueue.main.async {
                self.lastRealCompassHeading = deg
                if self.mode == .realSensors {
                    self.ekf.updateCompassHeading(degrees: deg)
                }
            }
        }
    }

    /// Called at 60 Hz by `CADisplayLink` in `TeslaMapSceneView`.
    /// Does NOT mutate `@Published` properties every frame; publishes HUD values at 8 Hz max.
    func tickFrame(dt: TimeInterval, timestamp: TimeInterval) {
        let clampedDt = max(1.0 / 120.0, min(0.1, dt))

        if mode == .demo3D {
            let (demoDets, limit) = demoSimulator.step(
                dt: clampedDt,
                liveGyroYawRate: latestGyroYawRate.value,
                ekf: ekf
            )
            tracker.coast(dt: clampedDt)
            tracker.update(detections: demoDets, egoHeading: ekf.heading, dt: clampedDt)
            pendingSpeedLimit.value = limit
            pending2DDetections.value = demoDets.map(\.det)
        } else {
            tracker.coast(dt: clampedDt)
            if let batch = pending3DDetections.value {
                pending3DDetections.value = nil
                tracker.update(detections: batch, egoHeading: ekf.heading, dt: clampedDt)
            }
        }

        liveTrackedActors = tracker.tracks
        predictedPath = pathPredictor.predict(
            egoPosENU: ekf.positionENU,
            egoHeading: ekf.heading,
            speedMPS: ekf.speed,
            yawRateCW: ekf.yawRate,
            actors: liveTrackedActors
        )

        // Throttle SwiftUI HUD updates to 8 Hz so SwiftUI never stalls SceneKit/MapKit
        if timestamp - lastHUDPublishTime >= 0.125 {
            lastHUDPublishTime = timestamp

            let newSpeed = Int(round(ekf.speed * 3.6))
            if speedKMH != newSpeed { speedKMH = newSpeed }

            let newSteer = round(predictedPath.steeringWheelDegrees)
            if abs(steeringWheelDegrees - newSteer) >= 1.0 { steeringWheelDegrees = newSteer }

            if hudObjectCount != liveTrackedActors.count { hudObjectCount = liveTrackedActors.count }

            if isMountCalibrated != calibrator.isCalibrated {
                isMountCalibrated = calibrator.isCalibrated
            }

            if let newLimit = pendingSpeedLimit.value, activeSpeedLimitKMH != newLimit {
                pendingSpeedLimit.value = nil
                activeSpeedLimitKMH = newLimit
            }

            if let dets2D = pending2DDetections.value {
                pending2DDetections.value = nil
                latestCameraDetections = dets2D
            }

            if obstacleWarningMeters != predictedPath.obstacleDistance {
                obstacleWarningMeters = predictedPath.obstacleDistance
            }
        }
    }

    // MARK: - CameraServiceDelegate (Neural Engine perception at 15 fps)

    func cameraService(_ service: CameraService,
                       didOutput pixelBuffer: CVPixelBuffer,
                       intrinsics: simd_float3x3?,
                       timestamp: TimeInterval) {
        guard mode == .realSensors, !isDetecting.value else { return }

        // Thermal-aware perception rate (15 fps nominal -> 8 fps serious)
        let minInterval: TimeInterval
        switch ProcessInfo.processInfo.thermalState {
        case .nominal, .fair: minInterval = 1.0 / 15.0
        case .serious: minInterval = 1.0 / 8.0
        case .critical: minInterval = 1.0 / 4.0
        @unknown default: minInterval = 1.0 / 12.0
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

        let snap = perceptionSnapshot.value
        let proj = projector
        frameCounter += 1
        // Run OCR sign recognition every ~0.8 s (every 12th detection frame) to save CPU/ANE
        let runSignOCRThisFrame = (frameCounter % 12 == 0)

        perceptionQueue.async { [weak self] in
            guard let self = self else { return }
            defer { self.isDetecting.value = false }

            var rawDets = self.detector.detect(pixelBuffer: pixelBuffer,
                                               orientation: snap.visionOrientation)
            if runSignOCRThisFrame {
                let signs = self.signRecognizer.recognizeSigns(pixelBuffer: pixelBuffer,
                                                               orientation: snap.visionOrientation)
                rawDets.append(contentsOf: signs)
                for s in signs {
                    if case .speedLimit(let v) = s.kind {
                        self.pendingSpeedLimit.value = v
                    }
                }
            }

            self.pending2DDetections.value = rawDets
            guard snap.isInitialized else { return }

            let fwd = forwardENU(snap.egoHeading)
            let right = rightENU(snap.egoHeading)
            var projected: [(det: CameraDetection, posENU: SIMD2<Double>)] = []
            projected.reserveCapacity(rawDets.count)

            for det in rawDets {
                guard let localCar = proj.projectToCarFrame(
                    box: det.normalizedTopLeftBox,
                    kind: det.kind,
                    cameraHeight: snap.cameraHeight,
                    cameraPitch: snap.cameraPitch,
                    cameraRoll: snap.cameraRoll,
                    cameraYawOffset: snap.cameraYawOffset
                ) else { continue }
                let worldPos = snap.egoENU + right * localCar.x + fwd * localCar.y
                projected.append((det, worldPos))
            }

            self.pending3DDetections.value = projected
        }
    }
}
