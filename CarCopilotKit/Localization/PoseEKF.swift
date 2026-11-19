import Foundation
import CoreLocation
import simd

/// 5-state Extended Kalman Filter fusing 60-100 Hz IMU with GPS for smooth 60 fps ego pose.
final class PoseEKF {
    private(set) var frame: LocalFrame?
    private(set) var east: Double = 0
    private(set) var north: Double = 0
    private(set) var speed: Double = 0
    /// Road heading in radians clockwise from true north (`0` = N, `pi/2` = E).
    private(set) var heading: Double = 0
    private(set) var gyroBias: Double = 0
    /// Filtered clockwise yaw rate (rad/s) with bias removed.
    private(set) var yawRate: Double = 0
    /// Cumulative ground distance traveled in metres (drives 1:1 scrolling of 3D lane dashes & trees).
    private(set) var distanceTraveled: Double = 0

    private var pPos: Double = 25.0
    private var pSpeed: Double = 4.0
    private var pHeading: Double = 0.25
    private var pBias: Double = 0.005
    private var hasReceivedInitialHeading = false

    var isInitialized: Bool { frame != nil }

    var coordinate: CLLocationCoordinate2D? {
        frame?.toGeo(SIMD2(east, north))
    }

    var positionENU: SIMD2<Double> { SIMD2(east, north) }

    func clear() {
        frame = nil
        east = 0
        north = 0
        speed = 0
        yawRate = 0
        distanceTraveled = 0
        hasReceivedInitialHeading = false
    }

    func reset(origin: CLLocationCoordinate2D, heading: Double = 0, speed: Double = 0) {
        self.frame = LocalFrame(origin: origin)
        self.east = 0
        self.north = 0
        self.speed = speed
        self.heading = Angle.wrapPi(heading)
        self.gyroBias = 0
        self.yawRate = 0
        self.distanceTraveled = 0
        self.pPos = 9.0
        self.pSpeed = 1.0
        self.pHeading = 0.08
        self.pBias = 0.002
    }

    /// IMU prediction step at `dt` seconds.
    func predict(dt: Double, measuredYawRateCW: Double, forwardAccel: Double) {
        guard frame != nil, dt > 0, dt < 1.0 else { return }

        let unbiasedYaw = measuredYawRateCW - gyroBias
        yawRate = yawRate * 0.78 + unbiasedYaw * 0.22

        if speed < 1.2 {
            if speed < 0.30 && abs(forwardAccel) < 0.40 {
                speed = max(0, speed * 0.85)
                if abs(measuredYawRateCW) < 0.03 {
                    gyroBias += 0.015 * (measuredYawRateCW - gyroBias)
                }
            } else {
                speed = max(0, min(65.0, speed + forwardAccel * dt))
                let ds = speed * dt
                east += ds * sin(heading)
                north += ds * cos(heading)
                distanceTraveled += ds
            }
            return
        }

        let maxPhysicalYawRate = speed / VehicleSpec.minTurnRadius
        let clampedVehicleYaw = max(-maxPhysicalYawRate, min(maxPhysicalYawRate, unbiasedYaw))

        let midHeading = heading + 0.5 * clampedVehicleYaw * dt
        heading = Angle.wrapPi(heading + clampedVehicleYaw * dt)
        speed = max(0, min(65.0, speed + forwardAccel * dt))
        let ds = speed * dt
        east += ds * sin(midHeading)
        north += ds * cos(midHeading)
        distanceTraveled += ds

        pPos += (0.8 + 0.15 * speed) * dt
        pSpeed += 0.6 * dt
        pHeading += 0.015 * dt
        pBias += 1e-5 * dt
    }

    func setInitialCompassHeadingIfNeeded(degrees: Double) {
        guard degrees >= 0, !hasReceivedInitialHeading else { return }
        hasReceivedInitialHeading = true
        heading = Angle.wrapPi(Angle.rad(degrees))
    }

    func updateGPS(coordinate: CLLocationCoordinate2D,
                   horizontalAccuracy: Double,
                   speedMPS: Double?,
                   courseDeg: Double?) {
        let initialHeading = (courseDeg ?? -1) >= 0 ? Angle.rad(courseDeg!) : heading
        let initialSpeed = max(0, speedMPS ?? 0)
        guard let frame = frame else {
            reset(origin: coordinate, heading: initialHeading, speed: initialSpeed)
            if (courseDeg ?? -1) >= 0 { hasReceivedInitialHeading = true }
            return
        }

        let meas = frame.toENU(coordinate)
        let dE = meas.x - east
        let dN = meas.y - north

        if hypot(dE, dN) > 300.0 {
            reset(origin: coordinate, heading: initialHeading, speed: initialSpeed)
            return
        }

        let rPos = pow(max(2.5, horizontalAccuracy), 2)
        let kPos = pPos / (pPos + rPos)
        east += kPos * dE
        north += kPos * dN
        pPos *= (1 - kPos)

        if let s = speedMPS, s >= 0 {
            let rSpeed = s < 0.3 ? 0.08 : 0.35
            let kSpeed = pSpeed / (pSpeed + rSpeed)
            speed = max(0, speed + kSpeed * (s - speed))
            if s < 0.25 && speed < 0.4 { speed = 0 }
            pSpeed *= (1 - kSpeed)
        } else if horizontalAccuracy < 15 && hypot(dE, dN) < 0.8 {
            speed *= 0.8
        }

        if let cDeg = courseDeg, cDeg >= 0, speed > 2.0 {
            hasReceivedInitialHeading = true
            let measHeading = Angle.wrapPi(Angle.rad(cDeg))
            let innov = Angle.wrapPi(measHeading - heading)
            let rHead = 0.04 / max(1.0, speed / 5.0)
            let kHead = pHeading / (pHeading + rHead)
            heading = Angle.wrapPi(heading + kHead * innov)
            pHeading *= (1 - kHead)
        }
    }
}
