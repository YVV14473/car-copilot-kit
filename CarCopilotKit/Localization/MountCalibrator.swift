import Foundation
import simd

/// Tracks the orientation of the iPhone in its windshield mount relative to the car and road plane,
/// and extracts both:
/// - `yawRateCW`: true vertical-axis clockwise yaw rate of the car (`dot(rotationRate, gravity)`), and
/// - `steeringRate`: steering input rate that responds both to real vehicle yaw in a windshield mount
///   and to tilting/turning the iPhone like a steering wheel (`-rotationRate.z`).
final class MountCalibrator {
    /// Height of the iPhone camera above the road in a 2017 Peugeot 3008 windshield mount (metres).
    var cameraHeight: Double = 1.32

    /// Smoothed gravity vector in CoreMotion device coordinates (unit length, pointing down).
    private(set) var gravityDevice = SIMD3<Double>(0, -1, 0)
    /// Instantaneous camera pitch above horizon (radians; negative = tilted down toward road).
    private(set) var cameraPitch: Double = Angle.rad(-6)
    /// Instantaneous camera roll (radians).
    private(set) var cameraRoll: Double = 0
    /// Reference roll captured at calibration time so holding the phone tilted like a wheel holds a steady turn.
    private var referenceRoll: Double = 0
    /// Smoothed steering yaw-rate equivalent (rad/s) driving the blue Tesla path ribbon.
    private(set) var steeringYawRate: Double = 0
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
        } else {
            gravityDevice = simd_normalize(gravityDevice * 0.90 + gUnit * 0.10)
        }

        let forwardDotG = -gravityDevice.z
        cameraPitch = asin(max(-0.95, min(0.95, -forwardDotG)))

        if abs(gravityDevice.y) >= abs(gravityDevice.x) {
            cameraRoll = atan2(gravityDevice.x, -gravityDevice.y)
        } else {
            let signX = gravityDevice.x >= 0 ? 1.0 : -1.0
            cameraRoll = atan2(gravityDevice.y * signX, abs(gravityDevice.x))
        }

        if !hasSample {
            referenceRoll = cameraRoll
            hasSample = true
            isCalibrated = true
        }

        // True vertical-axis clockwise yaw rate (rad/s viewed from above):
        let yawRateCW = simd_dot(rotationRate, gravityDevice)

        // Steering input for the trajectory ribbon: combines vertical yaw rate (car turning on road)
        // with roll tilt delta & z-gyro (when the user tilts the iPhone like a steering wheel).
        let rollDelta = Angle.wrapPi(cameraRoll - referenceRoll)
        let rollSteer = abs(rollDelta) > Angle.rad(2.0) ? (rollDelta * 0.85) : 0.0
        let rawSteerRate = yawRateCW - rotationRate.z * 0.55 + rollSteer
        steeringYawRate = steeringYawRate * 0.75 + rawSteerRate * 0.25

        // Forward horizontal acceleration along optical axis projected onto road plane.
        let opticalForward = SIMD3<Double>(0, 0, -1)
        let horizForwardRaw = opticalForward - simd_dot(opticalForward, gravityDevice) * gravityDevice
        let horizLen = simd_length(horizForwardRaw)
        let horizForward = horizLen > 1e-3 ? horizForwardRaw / horizLen : opticalForward
        let forwardAccel = simd_dot(userAcceleration, horizForward) * 9.80665

        return (yawRateCW, forwardAccel)
    }

    func calibrateNow() {
        referenceRoll = cameraRoll
        steeringYawRate = 0
        hasSample = false
        isCalibrated = true
    }
}
