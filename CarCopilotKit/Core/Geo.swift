import Foundation
import CoreLocation
import simd

/// Local tangent plane (East, North) in metres around an origin coordinate.
/// Accurate to a few centimetres over tens of kilometres, which is plenty for a drive.
struct LocalFrame {
    let origin: CLLocationCoordinate2D
    private let metersPerDegLat: Double
    private let metersPerDegLon: Double

    init(origin: CLLocationCoordinate2D) {
        self.origin = origin
        let lat = origin.latitude * .pi / 180
        metersPerDegLat = 111_132.92 - 559.82 * cos(2 * lat) + 1.175 * cos(4 * lat)
        metersPerDegLon = 111_412.84 * cos(lat) - 93.5 * cos(3 * lat)
    }

    func toENU(_ c: CLLocationCoordinate2D) -> SIMD2<Double> {
        SIMD2((c.longitude - origin.longitude) * metersPerDegLon,
              (c.latitude - origin.latitude) * metersPerDegLat)
    }

    func toGeo(_ p: SIMD2<Double>) -> CLLocationCoordinate2D {
        CLLocationCoordinate2D(latitude: origin.latitude + p.y / metersPerDegLat,
                               longitude: origin.longitude + p.x / metersPerDegLon)
    }
}

enum Angle {
    /// Wraps an angle to (-pi, pi].
    static func wrapPi(_ a: Double) -> Double {
        var x = fmod(a + .pi, 2 * .pi)
        if x < 0 { x += 2 * .pi }
        return x - .pi
    }
    static func deg(_ r: Double) -> Double { r * 180 / .pi }
    static func rad(_ d: Double) -> Double { d * .pi / 180 }
}

/// Unit vector (east, north) pointing along `heading` (radians, clockwise from north).
@inline(__always) func forwardENU(_ heading: Double) -> SIMD2<Double> {
    SIMD2(sin(heading), cos(heading))
}

/// Unit vector (east, north) pointing to the right of `heading`.
@inline(__always) func rightENU(_ heading: Double) -> SIMD2<Double> {
    SIMD2(cos(heading), -sin(heading))
}

/// ENU (metres) relative to a render origin → SceneKit coordinates (x = east, y = up, z = south).
@inline(__always) func sceneKitPosition(_ enu: SIMD2<Double>, height: Double = 0) -> SIMD3<Float> {
    SIMD3(Float(enu.x), Float(height), Float(-enu.y))
}

/// Thread-safe box for values shared between the camera queue and the main thread.
final class LockedBox<T> {
    private var stored: T
    private let lock = NSLock()
    init(_ value: T) { stored = value }
    var value: T {
        get { lock.lock(); defer { lock.unlock() }; return stored }
        set { lock.lock(); stored = newValue; lock.unlock() }
    }
}

enum Noise {
    /// Standard normal sample (Box–Muller).
    static func gaussian(_ sigma: Double = 1) -> Double {
        let u1 = Double.random(in: 1e-9..<1), u2 = Double.random(in: 0..<1)
        return sigma * sqrt(-2 * log(u1)) * cos(2 * .pi * u2)
    }
}
