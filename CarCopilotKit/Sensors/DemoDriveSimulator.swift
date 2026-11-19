import Foundation
import CoreLocation
import CoreGraphics
import simd

/// Built-in realistic urban driving simulator so the user can test the 3D Apple Maps view,
/// the Peugeot 3008 model, the gyroscope trajectory ribbon, pedestrians, cars, bikes and signs
/// right away (at home or in the Xcode Simulator) before mounting the phone in the car.
final class DemoDriveSimulator {
    /// Preset cities with Apple Maps Detailed City Experience (3D trees, road markings, landmarks).
    enum PresetCity: String, CaseIterable, Identifiable {
        case madrid = "Madrid (Castellana)"
        case paris = "París (Champs-Élysées)"
        case sanFrancisco = "San Francisco (Market St)"

        var id: String { rawValue }

        var origin: CLLocationCoordinate2D {
            switch self {
            case .madrid:
                return CLLocationCoordinate2D(latitude: 40.4460, longitude: -3.6910)
            case .paris:
                return CLLocationCoordinate2D(latitude: 48.8719, longitude: 2.3016)
            case .sanFrancisco:
                return CLLocationCoordinate2D(latitude: 37.7897, longitude: -122.4014)
            }
        }

        var initialHeadingRad: Double {
            switch self {
            case .madrid: return Angle.rad(5)          // North along Paseo de la Castellana
            case .paris: return Angle.rad(296)         // NW toward Arc de Triomphe
            case .sanFrancisco: return Angle.rad(230)  // SW along Market St
            }
        }
    }

    private(set) var elapsed: Double = 0
    var city: PresetCity = .madrid
    /// If true, uses the real iPhone gyroscope to steer the demo car when the user tilts/rotates the phone!
    var useLiveGyroForSteering: Bool = true

    func step(dt: Double,
              liveGyroYawRate: Double,
              ekf: PoseEKF) -> (detections: [(det: CameraDetection, posENU: SIMD2<Double>)],
                                speedLimit: Int) {
        if !ekf.isInitialized {
            ekf.reset(origin: city.origin, heading: city.initialHeadingRad, speed: 11.5)
        }
        elapsed += dt

        // Smooth urban speed profile (32 - 48 km/h) with gentle lane bends or live gyro steering
        let targetSpeed = 11.2 + 2.2 * sin(elapsed * 0.28)
        let accel = (targetSpeed - ekf.speed) * 1.4
        let syntheticYaw = 0.095 * sin(elapsed * 0.42) + 0.05 * cos(elapsed * 0.95)
        let yawRate = (useLiveGyroForSteering && abs(liveGyroYawRate) > 0.03)
            ? liveGyroYawRate
            : syntheticYaw

        ekf.predict(dt: dt, measuredYawRateCW: yawRate, forwardAccel: accel)

        let egoPos = ekf.positionENU
        let h = ekf.heading
        let fwd = forwardENU(h)
        let right = rightENU(h)

        // Generate surrounding traffic & pedestrians relative to the moving corridor
        var out: [(det: CameraDetection, posENU: SIMD2<Double>)] = []

        // 1) Lead car in same lane (18–26 m ahead)
        let leadFwd = 21.0 + 4.0 * sin(elapsed * 0.5)
        out.append((
            CameraDetection(kind: .car, confidence: 0.95,
                            normalizedTopLeftBox: CGRect(x: 0.44, y: 0.48, width: 0.12, height: 0.14)),
            egoPos + fwd * leadFwd
        ))

        // 2) Passing car in adjacent left lane
        let leftCarFwd = 10.0 + fmod(elapsed * 3.8, 34.0)
        out.append((
            CameraDetection(kind: .car, confidence: 0.92,
                            normalizedTopLeftBox: CGRect(x: 0.25, y: 0.50, width: 0.13, height: 0.14)),
            egoPos + fwd * leftCarFwd - right * 3.5
        ))

        // 3) Cyclist in right bike lane
        let bikeFwd = 13.0 + 3.5 * cos(elapsed * 0.45)
        out.append((
            CameraDetection(kind: .bicycle, confidence: 0.89,
                            normalizedTopLeftBox: CGRect(x: 0.68, y: 0.53, width: 0.06, height: 0.13)),
            egoPos + fwd * bikeFwd + right * 3.3
        ))

        // 4) Two pedestrians walking along the right pavement & one near crosswalk
        let ped1Fwd = 9.0 + fmod(elapsed * 2.1, 22.0)
        out.append((
            CameraDetection(kind: .person, confidence: 0.93,
                            normalizedTopLeftBox: CGRect(x: 0.78, y: 0.52, width: 0.05, height: 0.16)),
            egoPos + fwd * ped1Fwd + right * 5.2
        ))
        let ped2Fwd = 16.0 + fmod(elapsed * 1.7 + 9.0, 24.0)
        out.append((
            CameraDetection(kind: .person, confidence: 0.90,
                            normalizedTopLeftBox: CGRect(x: 0.16, y: 0.52, width: 0.05, height: 0.15)),
            egoPos + fwd * ped2Fwd - right * 5.6
        ))

        // 5) Delivery van / truck further ahead in right lane
        let truckFwd = 34.0 + 3.0 * sin(elapsed * 0.31)
        out.append((
            CameraDetection(kind: .truck, confidence: 0.88,
                            normalizedTopLeftBox: CGRect(x: 0.58, y: 0.42, width: 0.12, height: 0.17)),
            egoPos + fwd * truckFwd + right * 3.6
        ))

        // 6) Roadside speed limit sign (50 km/h or 30 km/h alternating every 25 s)
        let activeLimit = (Int(elapsed / 25.0) % 2 == 0) ? 50 : 30
        let signFwd = 26.0 - fmod(elapsed * ekf.speed, 24.0)
        if signFwd > 3.5 {
            out.append((
                CameraDetection(kind: .speedLimit(activeLimit), confidence: 0.96,
                                normalizedTopLeftBox: CGRect(x: 0.82, y: 0.36, width: 0.06, height: 0.09)),
                egoPos + fwd * signFwd + right * 4.4
            ))
        }

        // 7) Traffic light at intersection ahead
        let tlFwd = 30.0 - fmod(elapsed * ekf.speed * 0.5, 27.0)
        if tlFwd > 5.0 {
            out.append((
                CameraDetection(kind: .trafficLight(.green), confidence: 0.91,
                                normalizedTopLeftBox: CGRect(x: 0.75, y: 0.28, width: 0.04, height: 0.09)),
                egoPos + fwd * tlFwd + right * 4.7
            ))
        }

        return (out, activeLimit)
    }
}
