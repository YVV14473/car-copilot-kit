import Foundation
import simd

/// Tracks the orientation of the iPhone in its windshield mount relative to the car and road plane.
///
/// Key property: because `CMDeviceMotion.gravity` gives the downward unit vector in the device frame
/// at 100 Hz, we can extract:
/// - the car's vertical axis (for mount-independent clockwise yaw rate = `dot(omega, gravity)`), and
/// - the camera's instantaneous pitch and roll relative to the road plane (for monocular 3D ray casting),
/// regardless of whether the phone is mounted in portrait or landscape.
final class MountCalibrator {
    /// Height of the iPhone camera above the road in a 2017 Peugeot 3008 windshield mount (metres).
    var cameraHeight: Double = 1.32

    /// Smoothed gravity vector in CoreMotion device coordinates (unit length, pointing down).
    private(set) var gravityDevice = SIMD3<Double>(0, -1, 0)
    /// Instantaneous camera pitch above horizon (radians; negative = tilted down toward road).
    private(set) var cameraPitch: Double = Angle.rad(-6)
    /// Instantaneous camera roll (radians).
    private(set) var cameraRoll: Double = 0
    /// User-trimmed yaw offset if the mount is angled slightly toward the driver (radians).
    var cameraYawOffset: Double = 0
    private(set) var isCalibrated: Bool = false

    private var hasSample = false

    /// Updates from a CoreMotion device-motion sample (`gravity` in g, `rotationRate` in rad/s,
    /// `userAcceleration` in g). Returns `(yawRateCW, forwardAccelMPS2)`.
    func ingestDeviceMotion(gravity: SIMD3<Double>,
                            rotationRate: SIMD3<Double>,
                            userAcceleration: SIMD3<Double>) -> (yawRateCW: Double, forwardAccel: Double) {
        let gNorm = simd_length(gravity)
        let gUnit = gNorm > 1e-3 ? gravity / gNorm : SIMD3<Double>(0, -1, 0)

        if !hasSample {
            gravityDevice = gUnit
            hasSample = true
            isCalibrated = true
        } else {
            // Fast low-pass so road bumps don't jitter horizon, while hills track smoothly.
            gravityDevice = simd_normalize(gravityDevice * 0.92 + gUnit * 0.08)
        }

        // In CoreMotion device coordinates:
        // +X = right of screen, +Y = top of screen, +Z = out of screen toward driver,
        // so the rear camera optical axis points along -Z.
        // Forward component of gravity = dot(g, -Z) = -g.z.
        // When the camera tilts down toward the road, -Z points slightly down, so -g.z > 0 -> pitch < 0.
        let forwardDotG = -gravityDevice.z
        cameraPitch = asin(max(-0.95, min(0.95, -forwardDotG)))

        // Roll: angle between screen top/right and vertical plane.
        // Handles both portrait (|g.y| >= |g.x|) and landscape (|g.x| > |g.y|).
        if abs(gravityDevice.y) >= abs(gravityDevice.x) {
            cameraRoll = atan2(gravityDevice.x, -gravityDevice.y)
        } else {
            let signX = gravityDevice.x >= 0 ? 1.0 : -1.0
            cameraRoll = atan2(gravityDevice.y * signX, abs(gravityDevice.x))
        }

        // Clockwise yaw rate (rad/s when viewed from above):
        // Because CoreMotion `gravity` points downward, by right-hand rule `dot(omega, gravity)`
        // is positive for clockwise (right-turn) yaw regardless of portrait/landscape/tilt.
        let yawRateCW = simd_dot(rotationRate, gravityDevice)

        // Approximate forward horizontal acceleration along optical axis projected onto road plane.
        let opticalForward = SIMD3<Double>(0, 0, -1)
        let horizForwardRaw = opticalForward - simd_dot(opticalForward, gravityDevice) * gravityDevice
        let horizLen = simd_length(horizForwardRaw)
        let horizForward = horizLen > 1e-3 ? horizForwardRaw / horizLen : opticalForward
        let forwardAccel = simd_dot(userAcceleration, horizForward) * 9.80665

        return (yawRateCW, forwardAccel)
    }

    /// Re-zeros yaw trim and snapshots current gravity as the reference mount pose.
    func calibrateNow() {
        hasSample = false
        isCalibrated = true
    }
}
