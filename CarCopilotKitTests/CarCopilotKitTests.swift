import XCTest
import CoreLocation
import CoreGraphics
import simd
@testable import CarCopilotKit

final class CarCopilotKitTests: XCTestCase {

    func testLocalFrameRoundTripAccuracy() {
        let origin = CLLocationCoordinate2D(latitude: 40.4460, longitude: -3.6910)
        let frame = LocalFrame(origin: origin)
        let targetENU = SIMD2<Double>(145.3, -280.7)
        let geo = frame.toGeo(targetENU)
        let recovered = frame.toENU(geo)
        XCTAssertEqual(recovered.x, targetENU.x, accuracy: 0.01)
        XCTAssertEqual(recovered.y, targetENU.y, accuracy: 0.01)
    }

    func testMountCalibratorOrientationIndependentYawRate() {
        let cal = MountCalibrator()
        let portrait = cal.ingestDeviceMotion(
            gravity: SIMD3(0, -1, 0),
            rotationRate: SIMD3(0, -0.25, 0),
            userAcceleration: .zero
        )
        XCTAssertEqual(portrait.yawRateCW, 0.25, accuracy: 1e-4)

        let calLandscape = MountCalibrator()
        let landscape = calLandscape.ingestDeviceMotion(
            gravity: SIMD3(-1, 0, 0),
            rotationRate: SIMD3(-0.32, 0, 0),
            userAcceleration: .zero
        )
        XCTAssertEqual(landscape.yawRateCW, 0.32, accuracy: 1e-4)
    }

    func testPoseEKFPredictAndGPSUpdate() {
        let ekf = PoseEKF()
        let start = CLLocationCoordinate2D(latitude: 40.4460, longitude: -3.6910)
        ekf.reset(origin: start, heading: 0, speed: 10.0)

        for _ in 0..<60 {
            ekf.predict(dt: 1.0 / 60.0, measuredYawRateCW: 0, forwardAccel: 0)
        }
        XCTAssertEqual(ekf.north, 10.0, accuracy: 0.15)
        XCTAssertEqual(ekf.east, 0.0, accuracy: 0.05)
        XCTAssertEqual(ekf.distanceTraveled, 10.0, accuracy: 0.15)

        let gpsCoord = ekf.frame!.toGeo(SIMD2(0, 12.0))
        ekf.updateGPS(coordinate: gpsCoord, horizontalAccuracy: 3.0, speedMPS: 10.5, courseDeg: 0)
        XCTAssertGreaterThan(ekf.north, 10.2)
        XCTAssertGreaterThan(ekf.speed, 10.0)
    }

    func testPathPredictorBicycleModelAndObstacleWarning() {
        let predictor = PathPredictor()
        let actorInPath = TrackedActor(
            id: 1,
            kind: .car,
            confidence: 0.9,
            positionENU: SIMD2(0.2, 16.0),
            velocityENU: .zero,
            heading: 0,
            lastBox: .zero,
            ageFrames: 5,
            unseenSeconds: 0
        )

        var path: PredictedPath!
        for _ in 0..<8 {
            path = predictor.predict(
                egoPosENU: .zero,
                egoHeading: 0,
                speedMPS: 10.0,
                yawRateCW: 0.15,
                actors: [actorInPath]
            )
        }

        XCTAssertGreaterThan(path.curvature, 0.005)
        XCTAssertGreaterThan(path.roadWheelAngle, 0)
        XCTAssertGreaterThan(path.steeringWheelDegrees, 1.0)
        XCTAssertGreaterThan(path.localPoints.last!.x, 1.0)
        XCTAssertNotNil(path.obstacleDistance)
    }

    func testMonocularProjector3DPlacement() {
        let projector = MonocularProjector()
        let box = CGRect(x: 0.46, y: 0.46, width: 0.08, height: 0.22)
        let pos = projector.projectToCarFrame(
            box: box,
            kind: .person,
            cameraHeight: 1.32,
            cameraPitch: Angle.rad(-5),
            cameraRoll: 0
        )
        XCTAssertNotNil(pos)
        XCTAssertEqual(pos!.x, 0.0, accuracy: 0.3)
        XCTAssertGreaterThan(pos!.y, 5.0)
        XCTAssertLessThan(pos!.y, 25.0)
    }

    func testActorTrackerAssociatesAndLocksStaticTrafficLightsAndSigns() {
        let tracker = ActorTracker()
        let pedDet = CameraDetection(
            kind: .person,
            confidence: 0.92,
            normalizedTopLeftBox: CGRect(x: 0.5, y: 0.5, width: 0.05, height: 0.15)
        )
        tracker.update(detections: [(pedDet, SIMD2(2.0, 10.0))], egoHeading: 0, dt: 0.1)
        tracker.update(detections: [(pedDet, SIMD2(2.0, 10.5))], egoHeading: 0, dt: 0.1)
        XCTAssertEqual(tracker.tracks.count, 1)
        XCTAssertGreaterThan(tracker.tracks[0].velocityENU.y, 0.2)

        // Traffic light anchored at (4.5, 30.0) must NOT drift forward even if re-detected with depth jitter
        tracker.reset()
        let tlDet = CameraDetection(
            kind: .trafficLight(.green),
            confidence: 0.90,
            normalizedTopLeftBox: CGRect(x: 0.8, y: 0.3, width: 0.04, height: 0.09)
        )
        tracker.update(detections: [(tlDet, SIMD2(4.5, 30.0))], egoHeading: 0, dt: 0.1)
        tracker.update(detections: [(tlDet, SIMD2(4.5, 30.0))], egoHeading: 0, dt: 0.1)
        // Re-detection with +6 m monocular depth drift as car moves forward: must stay locked at 30.0 m!
        tracker.update(detections: [(tlDet, SIMD2(4.5, 36.0))], egoHeading: 0, dt: 0.1)
        XCTAssertEqual(tracker.tracks.count, 1)
        XCTAssertEqual(tracker.tracks[0].positionENU.y, 30.0, accuracy: 0.01)
        XCTAssertEqual(simd_length(tracker.tracks[0].velocityENU), 0.0, accuracy: 1e-5)
    }
}
