import Foundation
import CoreLocation
import CoreGraphics
import simd

/// Built-in urban driving simulator for testing at home.
///
/// Key guarantee:
/// - The ego car drives smoothly along the 3D avenue (`roadHeading = city.initialHeadingRad`),
///   and all surrounding vehicles, trucks, bikes, pedestrians and signs stay in their world-space lanes.
/// - Turning or tilting the iPhone ("girar el volante") steers ONLY the blue Tesla trajectory ribbon
///   and the HUD steering wheel indicator, NEVER spinning the map or the other vehicles!
final class DemoDriveSimulator {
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
            case .madrid: return Angle.rad(5)
            case .paris: return Angle.rad(296)
            case .sanFrancisco: return Angle.rad(230)
            }
        }
    }

    private(set) var elapsed: Double = 0
    var city: PresetCity = .madrid {
        didSet { elapsed = 0 }
    }

    func step(dt: Double,
              ekf: PoseEKF) -> (detections: [(det: CameraDetection, posENU: SIMD2<Double>)],
                                speedLimit: Int) {
        let roadHeading = city.initialHeadingRad
        if !ekf.isInitialized {
            ekf.reset(origin: city.origin, heading: roadHeading, speed: 11.0)
        }
        elapsed += dt

        // Advance smoothly along the avenue without rotating `ekf.heading` when the user tilts the phone
        let targetSpeed = 11.0
        let accel = (targetSpeed - ekf.speed) * 1.5
        ekf.predict(dt: dt, measuredYawRateCW: 0, forwardAccel: accel)

        let roadFwd = forwardENU(roadHeading)
        let roadRight = rightENU(roadHeading)
        let egoAlongRoad = simd_dot(ekf.positionENU, roadFwd)
        let roadAnchor = roadFwd * egoAlongRoad

        var out: [(det: CameraDetection, posENU: SIMD2<Double>)] = []

        // 1) Lead car in centre lane
        let leadFwd = 21.0 + 3.5 * sin(elapsed * 0.45)
        out.append((
            CameraDetection(kind: .car, confidence: 0.95,
                            normalizedTopLeftBox: CGRect(x: 0.44, y: 0.48, width: 0.12, height: 0.14)),
            roadAnchor + roadFwd * leadFwd
        ))

        // 2) Passing car in left lane (-3.5 m)
        let leftCarFwd = 10.0 + fmod(elapsed * 3.5, 34.0)
        out.append((
            CameraDetection(kind: .car, confidence: 0.92,
                            normalizedTopLeftBox: CGRect(x: 0.25, y: 0.50, width: 0.13, height: 0.14)),
            roadAnchor + roadFwd * leftCarFwd - roadRight * 3.5
        ))

        // 3) Cyclist in right bike lane (+3.3 m)
        let bikeFwd = 14.0 + 3.0 * cos(elapsed * 0.4)
        out.append((
            CameraDetection(kind: .bicycle, confidence: 0.89,
                            normalizedTopLeftBox: CGRect(x: 0.68, y: 0.53, width: 0.06, height: 0.13)),
            roadAnchor + roadFwd * bikeFwd + roadRight * 3.3
        ))

        // 4) Two pedestrians on sidewalks (+5.2 m and -5.6 m)
        let ped1Fwd = 9.0 + fmod(elapsed * 1.4, 22.0)
        out.append((
            CameraDetection(kind: .person, confidence: 0.93,
                            normalizedTopLeftBox: CGRect(x: 0.78, y: 0.52, width: 0.05, height: 0.16)),
            roadAnchor + roadFwd * ped1Fwd + roadRight * 5.2
        ))
        let ped2Fwd = 16.0 + fmod(elapsed * 1.3 + 9.0, 24.0)
        out.append((
            CameraDetection(kind: .person, confidence: 0.90,
                            normalizedTopLeftBox: CGRect(x: 0.16, y: 0.52, width: 0.05, height: 0.15)),
            roadAnchor + roadFwd * ped2Fwd - roadRight * 5.6
        ))

        // 5) Truck in right lane (+3.6 m)
        let truckFwd = 33.0 + 2.5 * sin(elapsed * 0.3)
        out.append((
            CameraDetection(kind: .truck, confidence: 0.88,
                            normalizedTopLeftBox: CGRect(x: 0.58, y: 0.42, width: 0.12, height: 0.17)),
            roadAnchor + roadFwd * truckFwd + roadRight * 3.6
        ))

        // 6) Fixed-position roadside speed limit signs every 60 m
        let activeLimit = 50
        let nextSignIndex = ceil((egoAlongRoad + 4.0) / 60.0)
        let signAlongRoad = nextSignIndex * 60.0
        if signAlongRoad - egoAlongRoad < 42.0 {
            out.append((
                CameraDetection(kind: .speedLimit(activeLimit), confidence: 0.96,
                                normalizedTopLeftBox: CGRect(x: 0.82, y: 0.36, width: 0.06, height: 0.09)),
                roadFwd * signAlongRoad + roadRight * 4.5
            ))
        }

        return (out, activeLimit)
    }
}
