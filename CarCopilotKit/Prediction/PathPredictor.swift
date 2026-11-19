import Foundation
import simd

struct PredictedPath {
    /// Ground ribbon centreline in car-local frame (`x` = right, `y` = forward from car centre, metres).
    let localPoints: [SIMD2<Double>]
    /// Same points in ENU world frame (metres).
    let worldPoints: [SIMD2<Double>]
    /// Signed path curvature (1/m, positive = turning right).
    let curvature: Double
    /// Equivalent front road-wheel steer angle (radians, positive = right).
    let roadWheelAngle: Double
    /// Equivalent steering-wheel angle in the Peugeot 3008 i-Cockpit (degrees).
    let steeringWheelDegrees: Double
    /// Distance to the closest actor inside the predicted corridor, if any (metres).
    let obstacleDistance: Double?
}

/// Kinematic bicycle-model path predictor driven by gyroscope yaw rate and speed.
final class PathPredictor {
    private var smoothedCurvature: Double = 0

    func predict(egoPosENU: SIMD2<Double>,
                 egoHeading: Double,
                 speedMPS: Double,
                 yawRateCW: Double,
                 steeringOverrideRad: Double? = nil,
                 actors: [TrackedActor],
                 pointCount: Int = 30) -> PredictedPath {
        let L = VehicleSpec.wheelbase
        let maxKappa = 1.0 / VehicleSpec.minTurnRadius

        let rawKappa: Double
        if let overrideSteer = steeringOverrideRad {
            rawKappa = tan(overrideSteer) / L
        } else if speedMPS > 0.7 {
            // Curvature kappa = omega / v, with floor on v at very low speed to avoid blow-up
            rawKappa = yawRateCW / max(speedMPS, 2.2)
        } else {
            // When parked, preview direction using recent yaw rate so user can test by rotating slightly
            rawKappa = yawRateCW * 0.18
        }

        let clampedKappa = max(-maxKappa, min(maxKappa, rawKappa))
        smoothedCurvature = smoothedCurvature * 0.80 + clampedKappa * 0.20
        if abs(smoothedCurvature) < 1e-4 { smoothedCurvature = 0 }

        let wheelAngle = atan(L * smoothedCurvature)
        let steeringDeg = Angle.deg(wheelAngle * VehicleSpec.steeringRatio)

        // Lookahead horizon scales smoothly with speed (22 m parked/city up to 52 m highway)
        let horizon = max(22.0, min(52.0, 16.0 + speedMPS * 2.2))
        let startForward = VehicleSpec.length * 0.45

        let fwd = forwardENU(egoHeading)
        let right = rightENU(egoHeading)

        var localPts: [SIMD2<Double>] = []
        var worldPts: [SIMD2<Double>] = []
        localPts.reserveCapacity(pointCount)
        worldPts.reserveCapacity(pointCount)

        for i in 0..<pointCount {
            let s = Double(i) / Double(max(1, pointCount - 1)) * horizon
            let xLocal: Double
            let yLocal: Double
            if abs(smoothedCurvature) < 1e-4 {
                xLocal = 0
                yLocal = startForward + s
            } else {
                let r = 1.0 / smoothedCurvature
                let theta = s * smoothedCurvature
                xLocal = r * (1.0 - cos(theta))
                yLocal = startForward + r * sin(theta)
            }
            let local = SIMD2(xLocal, yLocal)
            localPts.append(local)
            worldPts.append(egoPosENU + right * local.x + fwd * local.y)
        }

        // Corridor obstacle check (car half-width + safety margin)
        let halfCorridor = VehicleSpec.width * 0.5 + 0.45
        var minObstacleDist: Double?
        for actor in actors where !actor.kind.isRoadsideSign {
            for (idx, wp) in worldPts.enumerated() {
                let d = simd_distance(actor.positionENU, wp)
                if d < halfCorridor + actor.kind.collisionRadius {
                    let along = Double(idx) / Double(max(1, pointCount - 1)) * horizon
                    if minObstacleDist == nil || along < minObstacleDist! {
                        minObstacleDist = along
                    }
                }
            }
        }

        return PredictedPath(
            localPoints: localPts,
            worldPoints: worldPts,
            curvature: smoothedCurvature,
            roadWheelAngle: wheelAngle,
            steeringWheelDegrees: steeringDeg,
            obstacleDistance: minObstacleDist
        )
    }
}
