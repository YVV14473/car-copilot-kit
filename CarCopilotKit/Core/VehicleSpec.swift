import Foundation

/// Physical data of the Peugeot 3008 (2nd gen, 2017) used by the predictor and the renderer.
enum VehicleSpec {
    static let name = "Peugeot 3008 (2017)"
    static let length = 4.447        // m
    static let width = 1.841         // m (without mirrors)
    static let height = 1.624        // m
    static let wheelbase = 2.675     // m
    static let track = 1.58          // m
    /// Approximate steering ratio of the i-Cockpit compact steering wheel.
    static let steeringRatio = 14.5
    /// Max road-wheel angle (≈ 10.7 m kerb-to-kerb turning circle).
    static let maxWheelAngle = Angle.rad(36)

    /// Minimum turning radius at the rear axle.
    static var minTurnRadius: Double { wheelbase / tan(maxWheelAngle) }
}
