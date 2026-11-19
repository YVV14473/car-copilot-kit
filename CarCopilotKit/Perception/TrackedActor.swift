import Foundation
import CoreGraphics
import simd

enum TrafficLightState: String, Equatable {
    case red, amber, green, unknown
}

enum ActorKind: Equatable {
    case person
    case bicycle
    case motorcycle
    case car
    case bus
    case truck
    case trafficLight(TrafficLightState)
    case speedLimit(Int)
    case stopSign

    /// Typical physical height in metres (used for monocular distance fusion).
    var typicalHeight: Double {
        switch self {
        case .person: return 1.72
        case .bicycle: return 1.45
        case .motorcycle: return 1.48
        case .car: return 1.52
        case .bus: return 3.05
        case .truck: return 2.85
        case .trafficLight: return 0.85
        case .speedLimit, .stopSign: return 0.70
        }
    }

    var collisionRadius: Double {
        switch self {
        case .person: return 0.45
        case .bicycle, .motorcycle: return 0.65
        case .car: return 1.05
        case .bus, .truck: return 1.35
        case .trafficLight, .speedLimit, .stopSign: return 0.35
        }
    }

    var isRoadsideSign: Bool {
        switch self {
        case .trafficLight, .speedLimit, .stopSign: return true
        default: return false
        }
    }

    var label: String {
        switch self {
        case .person: return "Peatón"
        case .bicycle: return "Bici"
        case .motorcycle: return "Moto"
        case .car: return "Coche"
        case .bus: return "Bus"
        case .truck: return "Camión"
        case .trafficLight: return "Semáforo"
        case .speedLimit(let v): return "Límite \(v)"
        case .stopSign: return "STOP"
        }
    }
}

/// Raw 2D detection from the camera frame (normalized coordinates with origin at top-left: `0...1`).
struct CameraDetection {
    let kind: ActorKind
    let confidence: Float
    /// Normalized box in top-left image space (`minX`, `minY`, `width`, `height` in `0...1`).
    let normalizedTopLeftBox: CGRect
}

/// 3D tracked object in the local ENU world frame.
struct TrackedActor: Identifiable {
    let id: Int
    var kind: ActorKind
    var confidence: Float
    /// Filtered position in ENU metres relative to `PoseEKF.frame`.
    var positionENU: SIMD2<Double>
    /// Filtered velocity in ENU m/s.
    var velocityENU: SIMD2<Double>
    /// Heading in radians clockwise from North.
    var heading: Double
    /// Latest 2D camera bounding box for HUD preview overlay.
    var lastBox: CGRect
    var ageFrames: Int
    var unseenSeconds: Double

    var speedMPS: Double { simd_length(velocityENU) }
    var opacity: Double { max(0.0, min(1.0, 1.0 - unseenSeconds / 1.25)) }
}
