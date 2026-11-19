import Foundation
import CoreMotion
import simd

/// Streams 60 Hz fused device-motion (gravity, gyro rotation rate, linear acceleration) from CoreMotion.
final class MotionService {
    private let manager = CMMotionManager()
    private let queue: OperationQueue = {
        let q = OperationQueue()
        q.name = "carcopilot.motion"
        q.maxConcurrentOperationCount = 1
        q.qualityOfService = .userInteractive
        return q
    }()

    var onSample: ((_ timestamp: TimeInterval,
                    _ gravity: SIMD3<Double>,
                    _ rotationRate: SIMD3<Double>,
                    _ userAccel: SIMD3<Double>) -> Void)?

    func start() {
        guard manager.isDeviceMotionAvailable, !manager.isDeviceMotionActive else { return }
        manager.deviceMotionUpdateInterval = 1.0 / 60.0
        manager.startDeviceMotionUpdates(using: .xMagneticNorthZVertical, to: queue) { [weak self] motion, _ in
            guard let m = motion else { return }
            let g = SIMD3(m.gravity.x, m.gravity.y, m.gravity.z)
            let w = SIMD3(m.rotationRate.x, m.rotationRate.y, m.rotationRate.z)
            let a = SIMD3(m.userAcceleration.x, m.userAcceleration.y, m.userAcceleration.z)
            self?.onSample?(m.timestamp, g, w, a)
        }
    }

    func stop() {
        if manager.isDeviceMotionActive {
            manager.stopDeviceMotionUpdates()
        }
    }
}
