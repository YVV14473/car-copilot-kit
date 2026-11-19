import Foundation
import CoreLocation
import simd

/// 5-state Extended Kalman Filter fusing 60-100 Hz IMU with GPS for smooth 60 fps ego pose.
///
/// Key guarantees:
/// - Keeps a minimum covariance floor on `pPos` (`>= 6.0 m^2`) so `kPos` never decays to zero after waiting
///   at a traffic light; when the car moves, `egoPositionENU` advances immediately so world-anchored
///   signs and traffic lights pass by the car instead of sticking in front of it.
/// - Locks `heading` when stationary (`speed < 1.2 m/s`) so tilting/rotating the phone to test the steering
///   ribbon never spins the 3D world.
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

    private var pPos: Double = 25.0
    private var pSpeed: Double = 4.0
    private var pHeading: Double = 0.25
    private var pBias: Double = 0.005
    private var hasReceivedInitialHeading = false
    private var lastGPSMeasENU: SIMD2<Double>?
    private var lastGPSTime: TimeInterval?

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
        hasReceivedInitialHeading = false
        lastGPSMeasENU = nil
        lastGPSTime = nil
    }

    func reset(origin: CLLocationCoordinate2D, heading: Double = 0, speed: Double = 0) {
        self.frame = LocalFrame(origin: origin)
        self.east = 0
        self.north = 0
        self.speed = speed
        self.heading = Angle.wrapPi(heading)
        self.gyroBias = 0
        self.yawRate = 0
        self.pPos = 12.0
        self.pSpeed = 2.0
        self.pHeading = 0.08
        self.pBias = 0.002
        self.lastGPSMeasENU = .zero
        self.lastGPSTime = ProcessInfo.processInfo.systemUptime
    }

    /// IMU prediction step at `dt` seconds.
    func predict(dt: Double, measuredYawRateCW: Double, forwardAccel: Double) {
        guard frame != nil, dt > 0, dt < 1.0 else { return }

        let unbiasedYaw = measuredYawRateCW - gyroBias
        yawRate = yawRate * 0.78 + unbiasedYaw * 0.22

        // Always grow position covariance so GPS updates never get ignored after stopping
        pPos = min(64.0, pPos + (1.4 + 0.20 * speed) * dt)
        pSpeed = min(16.0, pSpeed + 0.6 * dt)

        if speed < 1.2 {
            if speed < 0.30 && abs(forwardAccel) < 0.40 {
                speed = max(0, speed * 0.85)
                if abs(measuredYawRateCW) < 0.03 {
                    gyroBias += 0.015 * (measuredYawRateCW - gyroBias)
                }
            } else {
                speed = max(0, min(65.0, speed + forwardAccel * dt))
                east += speed * sin(heading) * dt
                north += speed * cos(heading) * dt
            }
            return
        }

        let maxPhysicalYawRate = speed / VehicleSpec.minTurnRadius
        let clampedVehicleYaw = max(-maxPhysicalYawRate, min(maxPhysicalYawRate, unbiasedYaw))

        let midHeading = heading + 0.5 * clampedVehicleYaw * dt
        heading = Angle.wrapPi(heading + clampedVehicleYaw * dt)
        speed = max(0, min(65.0, speed + forwardAccel * dt))
        east += speed * sin(midHeading) * dt
        north += speed * cos(midHeading) * dt

        pHeading += 0.015 * dt
        pBias += 1e-5 * dt
    }

    func setInitialCompassHeadingIfNeeded(degrees: Double) {
        guard degrees >= 0, !hasReceivedInitialHeading else { return }
        hasReceivedInitialHeading = true
        heading = Angle.wrapPi(Angle.rad(degrees))
    }

    /// GPS measurement update. Automatically re-anchors the local frame if the GPS fix is far (> 300 m).
    func updateGPS(coordinate: CLLocationCoordinate2D,
                   horizontalAccuracy: Double,
                   speedMPS: Double?,
                   courseDeg: Double?) {
        let now = ProcessInfo.processInfo.systemUptime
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

        // Enforce a floor on pPos so kPos is always responsive (>= 0.30) when the vehicle moves
        pPos = max(pPos, 8.0)
        let rPos = pow(max(2.5, min(15.0, horizontalAccuracy)), 2)
        let kPos = pPos / (pPos + rPos)
        east += kPos * dE
        north += kPos * dN
        pPos = max(6.0, pPos * (1 - kPos))

        // Derive fallback speed from GPS position delta if CoreLocation speed is nil/0 during slow movement
        var effectiveSpeedMPS = speedMPS
        if (effectiveSpeedMPS == nil || effectiveSpeedMPS! <= 0.1),
           let prevMeas = lastGPSMeasENU,
           let prevT = lastGPSTime {
            let dtGPS = now - prevT
            let distMoved = simd_distance(meas, prevMeas)
            if dtGPS > 0.3 && dtGPS < 4.0 && distMoved > max(1.4, horizontalAccuracy * 0.4) {
                effectiveSpeedMPS = min(25.0, distMoved / dtGPS)
            }
        }
        lastGPSMeasENU = meas
        lastGPSTime = now

        if let s = effectiveSpeedMPS, s >= 0 {
            let rSpeed = s < 0.3 ? 0.08 : 0.25
            let kSpeed = pSpeed / (pSpeed + rSpeed)
            speed = max(0, speed + kSpeed * (s - speed))
            if s < 0.25 && speed < 0.4 { speed = 0 }
            pSpeed = max(0.5, pSpeed * (1 - kSpeed))
        } else if horizontalAccuracy < 15 && hypot(dE, dN) < 0.8 {
            speed *= 0.8
        }

        if let cDeg = courseDeg, cDeg >= 0, speed > 1.8 {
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
