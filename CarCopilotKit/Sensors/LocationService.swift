import Foundation
import CoreLocation
import simd

/// High-accuracy navigation GPS + compass service.
final class LocationService: NSObject, CLLocationManagerDelegate {
    private let manager = CLLocationManager()
    var onLocation: ((CLLocation) -> Void)?
    var onHeading: ((CLHeading) -> Void)?

    override init() {
        super.init()
        manager.delegate = self
        manager.desiredAccuracy = kCLLocationAccuracyBestForNavigation
        manager.activityType = .automotiveNavigation
        manager.distanceFilter = kCLDistanceFilterNone
        manager.headingFilter = 1.5
    }

    func start() {
        manager.requestWhenInUseAuthorization()
        manager.startUpdatingLocation()
        if CLLocationManager.headingAvailable() {
            manager.startUpdatingHeading()
        }
        // Deliver cached location immediately if available so the map jumps to the user's real location at launch
        if let cached = manager.location, cached.horizontalAccuracy > 0 {
            onLocation?(cached)
        }
    }

    func stop() {
        manager.stopUpdatingLocation()
        manager.stopUpdatingHeading()
    }

    func updateHeadingOrientation(forGravity g: SIMD3<Double>) {
        let target: CLDeviceOrientation
        if abs(g.x) > abs(g.y) {
            target = g.x < 0 ? .landscapeLeft : .landscapeRight
        } else {
            target = g.y <= 0 ? .portrait : .portraitUpsideDown
        }
        if manager.headingOrientation != target {
            manager.headingOrientation = target
        }
    }

    func locationManagerDidChangeAuthorization(_ manager: CLLocationManager) {
        let status = manager.authorizationStatus
        if status == .authorizedWhenInUse || status == .authorizedAlways {
            manager.startUpdatingLocation()
            if CLLocationManager.headingAvailable() {
                manager.startUpdatingHeading()
            }
            if let cached = manager.location, cached.horizontalAccuracy > 0 {
                onLocation?(cached)
            }
        }
    }

    func locationManager(_ manager: CLLocationManager, didUpdateLocations locations: [CLLocation]) {
        guard let loc = locations.last, loc.horizontalAccuracy > 0 else { return }
        onLocation?(loc)
    }

    func locationManager(_ manager: CLLocationManager, didUpdateHeading newHeading: CLHeading) {
        guard newHeading.headingAccuracy >= 0 else { return }
        onHeading?(newHeading)
    }
}
