import Foundation
import CoreLocation
import CoreGraphics
import simd

/// Built-in urban driving simulator for testing at home.
///
/// Key guarantee for traffic lights and signs:
/// - Both speed limit signs (every 55 m) and traffic lights (every 85 m) are placed at STRICTLY FIXED
///   world meter milestones (`roadFwd * fixedMilestoneMeters + roadRight * 4.4`) along the avenue.
/// - They NEVER move with `egoPos`; as the Peugeot 3008 drives forward along the avenue, they stay
///   bolted to the sidewalk at their fixed world coordinates and pass smoothly behind the car!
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

        let targetSpeed = 11.0
        let accel = (targetSpeed - ekf.speed) * 1.5
        ekf.predict(dt: dt, measuredYawRateCW: 0, forwardAccel: accel)

        let roadFwd = forwardENU(roadHeading)
        let roadRight = rightENU(roadHeading)
        let egoAlongRoad = simd_dot(ekf.positionENU, roadFwd)
        let roadAnchor = roadFwd * egoAlongRoad

        var out: [(det: CameraDetection, posENU: SIMD2<Double>)] = []

        // 1) Lead car in centre lane
        let leadFwd = 19.0 + 3.0 * sin(elapsed * 0.45)
        out.append((
            CameraDetection(kind: .car, confidence: 0.95,
                            normalizedTopLeftBox: CGRect(x: 0.44, y: 0.48, width: 0.12, height: 0.14)),
            roadAnchor + roadFwd * leadFwd
        ))

        // 2) Passing car in left lane (-3.5 m)
        let leftCarFwd = 8.0 + fmod(elapsed * 3.5, 32.0)
        out.append((
            CameraDetection(kind: .car, confidence: 0.92,
                            normalizedTopLeftBox: CGRect(x: 0.25, y: 0.50, width: 0.13, height: 0.14)),
            roadAnchor + roadFwd * leftCarFwd - roadRight * 3.5
        ))

        // 3) Cyclist in right bike lane (+3.3 m)
        let bikeFwd = 13.0 + 2.5 * cos(elapsed * 0.4)
        out.append((
            CameraDetection(kind: .bicycle, confidence: 0.89,
                            normalizedTopLeftBox: CGRect(x: 0.68, y: 0.53, width: 0.06, height: 0.13)),
            roadAnchor + roadFwd * bikeFwd + roadRight * 3.3
        ))

        // 4) Pedestrians walking along the sidewalks at realistic 1.35 m/s ground speed
        // (anchored to world coordinates + 1.35 m/s * elapsed, NOT glued to car speed!)
        let ped1Milestone = floor(egoAlongRoad / 30.0) * 30.0 + 18.0 + fmod(elapsed * 1.35, 14.0)
        if ped1Milestone - egoAlongRoad > -3.0 && ped1Milestone - egoAlongRoad < 35.0 {
            out.append((
                CameraDetection(kind: .person, confidence: 0.93,
                                normalizedTopLeftBox: CGRect(x: 0.78, y: 0.52, width: 0.05, height: 0.16)),
                roadFwd * ped1Milestone + roadRight * 5.0
            ))
        }
        let ped2Milestone = floor((egoAlongRoad + 15.0) / 30.0) * 30.0 + 8.0 + fmod(elapsed * 1.25, 14.0)
        if ped2Milestone - egoAlongRoad > -3.0 && ped2Milestone - egoAlongRoad < 35.0 {
            out.append((
                CameraDetection(kind: .person, confidence: 0.90,
                                normalizedTopLeftBox: CGRect(x: 0.16, y: 0.52, width: 0.05, height: 0.15)),
                roadFwd * ped2Milestone - roadRight * 5.2
            ))
        }

        // 5) Truck in right lane (+3.6 m)
        let truckFwd = 28.0 + 2.5 * sin(elapsed * 0.3)
        out.append((
            CameraDetection(kind: .truck, confidence: 0.88,
                            normalizedTopLeftBox: CGRect(x: 0.58, y: 0.42, width: 0.12, height: 0.17)),
            roadAnchor + roadFwd * truckFwd + roadRight * 3.6
        ))

        // 6) STRICTLY FIXED world-coordinate speed limit signs every 55 m along the avenue
        let activeLimit = 50
        let signSpacing = 55.0
        let nextSignIdx = ceil((egoAlongRoad - 2.0) / signSpacing)
        let signWorldMeters = max(1.0, nextSignIdx) * signSpacing
        let signRelDist = signWorldMeters - egoAlongRoad
        if signRelDist > -2.0 && signRelDist < 42.0 {
            out.append((
                CameraDetection(kind: .speedLimit(activeLimit), confidence: 0.96,
                                normalizedTopLeftBox: CGRect(x: 0.82, y: 0.36, width: 0.06, height: 0.09)),
                roadFwd * signWorldMeters + roadRight * 4.5
            ))
        }

        // 7) STRICTLY FIXED world-coordinate traffic lights every 85 m along the avenue
        let tlSpacing = 85.0
        let nextTLIdx = ceil((egoAlongRoad - 2.0) / tlSpacing)
        let tlWorldMeters = max(1.0, nextTLIdx) * tlSpacing
        let tlRelDist = tlWorldMeters - egoAlongRoad
        if tlRelDist > -2.0 && tlRelDist < 46.0 {
            out.append((
                CameraDetection(kind: .trafficLight(.green), confidence: 0.94,
                                normalizedTopLeftBox: CGRect(x: 0.76, y: 0.28, width: 0.04, height: 0.09)),
                roadFwd * tlWorldMeters + roadRight * 4.7
            ))
        }

        return (out, activeLimit)
    }
}
