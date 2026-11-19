import Foundation
import CoreLocation
import simd

/// 5-state Extended Kalman Filter fusing 60-100 Hz IMU with 1 Hz GPS for smooth 60 fps ego pose.
///
/// State vector: `[east (m), north (m), speed (m/s), heading (rad CW from North), gyroBias (rad/s)]`.
final class PoseEKF {
    private(set) var frame: LocalFrame?
    private(set) var east: Double = 0
    private(set) var north: Double = 0
    private(set) var speed: Double = 0
    /// Heading in radians clockwise from true north (`0` = N, `pi/2` = E).
    private(set) var heading: Double = 0
    private(set) var gyroBias: Double = 0
    /// Filtered clockwise yaw rate (rad/s) with bias removed.
    private(set) var yawRate: Double = 0

    // Diagonal covariance approximation (fast, unconditionally positive, sufficient for loosely-coupled 2D pose)
    private var pPos: Double = 25.0       // m^2
    private var pSpeed: Double = 4.0      // (m/s)^2
    private var pHeading: Double = 0.25   // rad^2
    private var pBias: Double = 0.005     // (rad/s)^2

    var isInitialized: Bool { frame != nil }

    var coordinate: CLLocationCoordinate2D? {
        frame?.toGeo(SIMD2(east, north))
    }

    var positionENU: SIMD2<Double> { SIMD2(east, north) }

    func reset(origin: CLLocationCoordinate2D, heading: Double = 0, speed: Double = 0) {
        self.frame = LocalFrame(origin: origin)
        self.east = 0
        self.north = 0
        self.speed = speed
        self.heading = Angle.wrapPi(heading)
        self.gyroBias = 0
        self.yawRate = 0
        self.pPos = 9.0
        self.pSpeed = 1.0
        self.pHeading = 0.08
        self.pBias = 0.002
    }

    /// IMU prediction step at `dt` seconds.
    func predict(dt: Double, measuredYawRateCW: Double, forwardAccel: Double) {
        guard frame != nil, dt > 0, dt < 1.0 else { return }

        let unbiasedYaw = measuredYawRateCW - gyroBias
        // Low-pass yaw rate for smooth path ribbon
        yawRate = yawRate * 0.75 + unbiasedYaw * 0.25

        // Dead-reckoning guard: when nearly stopped, suppress gyro drift and accel creep
        if speed < 0.25 && abs(forwardAccel) < 0.35 {
            speed = max(0, speed * 0.9)
            // Stationary bias learning
            if abs(measuredYawRateCW) < 0.08 {
                let kBias = 0.02
                gyroBias += kBias * (measuredYawRateCW - gyroBias)
            }
            return
        }

        let midHeading = heading + 0.5 * unbiasedYaw * dt
        heading = Angle.wrapPi(heading + unbiasedYaw * dt)
        speed = max(0, min(65.0, speed + forwardAccel * dt))
        east += speed * sin(midHeading) * dt
        north += speed * cos(midHeading) * dt

        // Process noise growth
        pPos += (0.8 + 0.15 * speed) * dt
        pSpeed += 0.6 * dt
        pHeading += 0.015 * dt
        pBias += 1e-5 * dt
    }

    /// GPS measurement update.
    func updateGPS(coordinate: CLLocationCoordinate2D,
                   horizontalAccuracy: Double,
                   speedMPS: Double?,
                   courseDeg: Double?) {
        let initialHeading = (courseDeg ?? -1) >= 0 ? Angle.rad(courseDeg!) : heading
        let initialSpeed = max(0, speedMPS ?? 0)
        guard let frame = frame else {
            reset(origin: coordinate, heading: initialHeading, speed: initialSpeed)
            return
        }

        let meas = frame.toENU(coordinate)
        let rPos = pow(max(2.5, horizontalAccuracy), 2)
        let kPos = pPos / (pPos + rPos)
        let dE = meas.x - east
        let dN = meas.y - north
        east += kPos * dE
        north += kPos * dN
        pPos *= (1 - kPos)

        if let s = speedMPS, s >= 0 {
            let rSpeed = 0.35
            let kSpeed = pSpeed / (pSpeed + rSpeed)
            speed = max(0, speed + kSpeed * (s - speed))
            pSpeed *= (1 - kSpeed)
        }

        if let cDeg = courseDeg, cDeg >= 0, speed > 2.2 {
            let measHeading = Angle.wrapPi(Angle.rad(cDeg))
            let innov = Angle.wrapPi(measHeading - heading)
            let rHead = 0.04 / max(1.0, speed / 5.0)
            let kHead = pHeading / (pHeading + rHead)
            heading = Angle.wrapPi(heading + kHead * innov)
            pHeading *= (1 - kHead)
        }
    }
}
