import Foundation
import CoreGraphics
import simd

/// Projects 2D normalized camera bounding boxes into 3D car-local ground coordinates (`right`, `forward` in metres)
/// by fusing ground-plane ray intersection (calibrated camera height & live IMU pitch/roll) with class physical size.
struct MonocularProjector {
    /// Horizontal & vertical field of view of the iPhone 14 Pro 24 mm main wide camera (16:9 video crop).
    var horizontalFOV: Double = Angle.rad(69.0)
    var verticalFOV: Double = Angle.rad(42.5)

    /// Updates FOV from an `AVCaptureSession` intrinsic matrix attachment when available.
    mutating func updateFromIntrinsics(_ k: simd_float3x3, width: Int, height: Int) {
        let fx = Double(k.columns.0.x)
        let fy = Double(k.columns.1.y)
        guard fx > 100, fy > 100, width > 0, height > 0 else { return }
        horizontalFOV = 2.0 * atan(Double(width) / (2.0 * fx))
        verticalFOV = 2.0 * atan(Double(height) / (2.0 * fy))
    }

    /// Converts a top-left normalized box (`0...1`) to `(lateralRight, forward)` metres relative to the car centre.
    func projectToCarFrame(box: CGRect,
                           kind: ActorKind,
                           cameraHeight: Double,
                           cameraPitch: Double,
                           cameraRoll: Double,
                           cameraYawOffset: Double = 0) -> SIMD2<Double>? {
        let boxH = max(0.012, Double(box.height))
        let uCenter = Double(box.midX) - 0.5
        let vBottom = Double(box.maxY) - 0.5

        let tanHalfH = tan(horizontalFOV * 0.5)
        let tanHalfV = tan(verticalFOV * 0.5)

        // Un-roll image coordinate around optical axis
        let cosR = cos(-cameraRoll), sinR = sin(-cameraRoll)
        let u = uCenter * cosR - vBottom * sinR
        let v = uCenter * sinR + vBottom * cosR

        // 1) Size-prior distance from apparent angular height
        let focalNormY = 1.0 / (2.0 * tanHalfV)
        let distSize = (kind.typicalHeight * focalNormY) / boxH

        // 2) Ground-plane ray intersection with road at -cameraHeight
        // Angle of bottom pixel below optical axis (positive downward)
        let pixelDownAngle = atan(v * 2.0 * tanHalfV)
        // Total downward angle below horizon: (-cameraPitch) + pixelDownAngle
        let totalDownAngle = (-cameraPitch) + pixelDownAngle

        let forward: Double
        if !kind.isRoadsideSign && totalDownAngle > Angle.rad(1.6) {
            let distGround = cameraHeight / tan(totalDownAngle)
            // Blend: ground ray is very accurate between 4 m and 30 m; size prior stabilizes far range & pitch bumps
            let wGround = max(0.25, min(0.75, 1.0 - distSize / 55.0))
            forward = wGround * distGround + (1.0 - wGround) * distSize
        } else {
            forward = distSize
        }

        let clampedForward = max(2.0, min(90.0, forward))
        let yawAngle = atan(u * 2.0 * tanHalfH) + cameraYawOffset
        var lateralRight = clampedForward * tan(yawAngle)

        // Roadside signs sit slightly outside the lane edge even if detected near centre on curves
        if kind.isRoadsideSign && abs(lateralRight) < 2.1 {
            lateralRight = (lateralRight >= 0 ? 1 : -1) * 2.4
        }

        return SIMD2(lateralRight, clampedForward)
    }
}
