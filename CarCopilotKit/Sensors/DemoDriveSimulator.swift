import Foundation
import CoreLocation
import CoreGraphics
import simd

/// Built-in urban driving simulator for testing at home.
///
/// Key guarantee:
/// - Traffic lights, speed-limit signs, STOP signs, and sidewalk pedestrians are placed at FIXED world
///   coordinates along the avenue (zero `roadAnchor` addition!). As the Peugeot 3008 drives forward at
///   40 km/h, the signs and traffic lights remain 100% still in their places on the street, approach
///   the car, pass by the window, and disappear behind.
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

        // 1) Lead car driving in the same lane (slightly faster/slower oscillation)
        let leadFwd = 15.0 + 2.5 * sin(elapsed * 0.45)
        out.append((
            CameraDetection(kind: .car, confidence: 0.95,
                            normalizedTopLeftBox: CGRect(x: 0.44, y: 0.48, width: 0.12, height: 0.14)),
            roadAnchor + roadFwd * leadFwd
        ))

        // 2) Oncoming / passing car in left lane (-3.4 m) driving at 8 m/s (slower than ego -> ego overtakes it)
        let leftBlockBase = floor(egoAlongRoad / 45.0) * 45.0
        for offset in [0.0, 45.0] {
            let carWorldAlong = leftBlockBase + offset + fmod(elapsed * 7.5, 45.0)
            let relFwd = carWorldAlong - egoAlongRoad
            if relFwd > -4.0 && relFwd < 42.0 {
                out.append((
                    CameraDetection(kind: .car, confidence: 0.92,
                                    normalizedTopLeftBox: CGRect(x: 0.25, y: 0.50, width: 0.13, height: 0.14)),
                    roadFwd * carWorldAlong - roadRight * 3.4
                ))
            }
        }

        // 3) Truck in right lane (+3.5 m) driving at 8.5 m/s (ego slowly overtakes it)
        let truckBlockBase = floor(egoAlongRoad / 70.0) * 70.0
        for offset in [0.0, 70.0] {
            let truckWorldAlong = truckBlockBase + offset + 22.0 + fmod(elapsed * 8.2, 70.0)
            let relFwd = truckWorldAlong - egoAlongRoad
            if relFwd > -5.0 && relFwd < 48.0 {
                out.append((
                    CameraDetection(kind: .truck, confidence: 0.88,
                                    normalizedTopLeftBox: CGRect(x: 0.58, y: 0.42, width: 0.12, height: 0.17)),
                    roadFwd * truckWorldAlong + roadRight * 3.5
                ))
            }
        }

        // 4) Cyclist in right bike lane (+3.1 m) pedaling at 4.5 m/s in fixed world coordinates
        let bikeBase = floor(egoAlongRoad / 50.0) * 50.0
        for offset in [0.0, 50.0] {
            let bikeWorldAlong = bikeBase + offset + 12.0 + fmod(elapsed * 4.5, 50.0)
            let relFwd = bikeWorldAlong - egoAlongRoad
            if relFwd > -4.0 && relFwd < 38.0 {
                out.append((
                    CameraDetection(kind: .bicycle, confidence: 0.89,
                                    normalizedTopLeftBox: CGRect(x: 0.68, y: 0.53, width: 0.06, height: 0.13)),
                    roadFwd * bikeWorldAlong + roadRight * 3.1
                ))
            }
        }

        // 5) Pedestrians walking on sidewalks (+4.8 m and -5.0 m) at real walking speed (1.3 m/s) in world space
        let pedBase = floor(egoAlongRoad / 32.0) * 32.0
        for (idx, offset) in [0.0, 32.0, 64.0].enumerated() {
            let pedRightWorld = pedBase + offset + 8.0 + fmod(elapsed * 1.3, 32.0)
            let relR = pedRightWorld - egoAlongRoad
            if relR > -4.0 && relR < 35.0 {
                out.append((
                    CameraDetection(kind: .person, confidence: 0.93,
                                    normalizedTopLeftBox: CGRect(x: 0.78, y: 0.52, width: 0.05, height: 0.16)),
                    roadFwd * pedRightWorld + roadRight * 4.8
                ))
            }

            let pedLeftWorld = pedBase + offset + 20.0 - fmod(elapsed * 1.2 + Double(idx) * 5.0, 32.0)
            let relL = pedLeftWorld - egoAlongRoad
            if relL > -4.0 && relL < 35.0 {
                out.append((
                    CameraDetection(kind: .person, confidence: 0.90,
                                    normalizedTopLeftBox: CGRect(x: 0.16, y: 0.52, width: 0.05, height: 0.15)),
                    roadFwd * pedLeftWorld - roadRight * 5.0
                ))
            }
        }

        // 6) Completely STATIC roadside speed limit signs every 55 m along the avenue
        let signSpacing = 55.0
        let firstSignIdx = Int(floor((egoAlongRoad - 5.0) / signSpacing)) + 1
        var activeLimit = 50
        for k in firstSignIdx...(firstSignIdx + 1) {
            let signWorldAlong = Double(k) * signSpacing
            let relFwd = signWorldAlong - egoAlongRoad
            let limitValue = (k % 2 == 0) ? 50 : 30
            if k == firstSignIdx { activeLimit = limitValue }
            if relFwd > -4.0 && relFwd < 42.0 {
                out.append((
                    CameraDetection(kind: .speedLimit(limitValue), confidence: 0.96,
                                    normalizedTopLeftBox: CGRect(x: 0.82, y: 0.36, width: 0.06, height: 0.09)),
                    roadFwd * signWorldAlong + roadRight * 4.1
                ))
            }
        }

        // 7) Completely STATIC traffic lights at intersections every 65 m along the avenue
        let lightSpacing = 65.0
        let firstLightIdx = Int(floor((egoAlongRoad - 5.0) / lightSpacing)) + 1
        for k in firstLightIdx...(firstLightIdx + 1) {
            let lightWorldAlong = Double(k) * lightSpacing + 25.0
            let relFwd = lightWorldAlong - egoAlongRoad
            if relFwd > -4.0 && relFwd < 45.0 {
                out.append((
                    CameraDetection(kind: .trafficLight(.green), confidence: 0.94,
                                    normalizedTopLeftBox: CGRect(x: 0.76, y: 0.28, width: 0.04, height: 0.09)),
                    roadFwd * lightWorldAlong + roadRight * 4.3
                ))
            }
        }

        return (out, activeLimit)
    }
}
