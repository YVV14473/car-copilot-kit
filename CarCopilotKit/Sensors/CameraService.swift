import Foundation
import AVFoundation
import CoreVideo
import ImageIO
import UIKit
import simd

protocol CameraServiceDelegate: AnyObject {
    func cameraService(_ service: CameraService,
                       didOutput pixelBuffer: CVPixelBuffer,
                       intrinsics: simd_float3x3?,
                       timestamp: TimeInterval)
}

/// Manages the iPhone 14 Pro rear wide camera at 720p/30fps with intrinsic matrix delivery enabled.
/// Using 1280x720 (instead of 1080p) cuts pixel-buffer scaling overhead by 2.25x for the 640x640 YOLO11n Core ML input.
final class CameraService: NSObject, AVCaptureVideoDataOutputSampleBufferDelegate {
    let session = AVCaptureSession()
    weak var delegate: CameraServiceDelegate?

    private let sessionQueue = DispatchQueue(label: "carcopilot.camera.session", qos: .userInitiated)
    private let outputQueue = DispatchQueue(label: "carcopilot.camera.output", qos: .userInitiated)
    private var isConfigured = false
    private(set) var isRunning = false

    func start() {
        sessionQueue.async { [weak self] in
            guard let self = self else { return }
            if !self.isConfigured {
                self.configureSession()
            }
            guard self.isConfigured, !self.session.isRunning else { return }
            self.session.startRunning()
            self.isRunning = true
        }
    }

    func stop() {
        sessionQueue.async { [weak self] in
            guard let self = self, self.session.isRunning else { return }
            self.session.stopRunning()
            self.isRunning = false
        }
    }

    private func configureSession() {
        let status = AVCaptureDevice.authorizationStatus(for: .video)
        if status == .notDetermined {
            let sem = DispatchSemaphore(value: 0)
            AVCaptureDevice.requestAccess(for: .video) { _ in sem.signal() }
            sem.wait()
        }
        guard AVCaptureDevice.authorizationStatus(for: .video) == .authorized else { return }

        session.beginConfiguration()
        if session.canSetSessionPreset(.hd1280x720) {
            session.sessionPreset = .hd1280x720
        }

        guard let device = AVCaptureDevice.default(.builtInWideAngleCamera, for: .video, position: .back),
              let input = try? AVCaptureDeviceInput(device: device),
              session.canAddInput(input) else {
            session.commitConfiguration()
            return
        }
        session.addInput(input)

        if (try? device.lockForConfiguration()) != nil {
            if device.isFocusModeSupported(.continuousAutoFocus) {
                device.focusMode = .continuousAutoFocus
            }
            device.activeVideoMinFrameDuration = CMTime(value: 1, timescale: 30)
            device.activeVideoMaxFrameDuration = CMTime(value: 1, timescale: 30)
            device.unlockForConfiguration()
        }

        let output = AVCaptureVideoDataOutput()
        output.alwaysDiscardsLateVideoFrames = true
        output.videoSettings = [
            kCVPixelBufferPixelFormatTypeKey as String: kCVPixelFormatType_32BGRA
        ]
        output.setSampleBufferDelegate(self, queue: outputQueue)
        if session.canAddOutput(output) {
            session.addOutput(output)
        }

        if let conn = output.connection(with: .video) {
            if conn.isVideoStabilizationSupported {
                conn.preferredVideoStabilizationMode = .off
            }
            if conn.isCameraIntrinsicMatrixDeliverySupported {
                conn.isCameraIntrinsicMatrixDeliveryEnabled = true
            }
        }

        session.commitConfiguration()
        isConfigured = true
    }

    /// Maps the gravity vector in device coordinates to the upright `CGImagePropertyOrientation`
    /// for a rear-camera pixel buffer (whose native sensor orientation is landscape-left `.up`).
    static func visionOrientation(forGravity g: SIMD3<Double>) -> CGImagePropertyOrientation {
        if abs(g.x) > abs(g.y) {
            // Landscape: g.x < 0 is landscape-left (home indicator at bottom, rear camera upright = .up)
            return g.x < 0 ? .up : .down
        } else {
            // Portrait: g.y < 0 is normal portrait (rear camera sensor rotated 90 deg CW = .right)
            return g.y <= 0 ? .right : .left
        }
    }

    func captureOutput(_ output: AVCaptureOutput,
                       didOutput sampleBuffer: CMSampleBuffer,
                       from connection: AVCaptureConnection) {
        guard let pb = CMSampleBufferGetImageBuffer(sampleBuffer) else { return }
        let pts = CMSampleBufferGetPresentationTimeStamp(sampleBuffer).seconds

        var intrinsics: simd_float3x3?
        if let attachment = CMGetAttachment(sampleBuffer,
                                            key: kCMSampleBufferAttachmentKey_CameraIntrinsicMatrix,
                                            attachmentModeOut: nil) as? Data,
           attachment.count >= MemoryLayout<simd_float3x3>.size {
            intrinsics = attachment.withUnsafeBytes { $0.load(as: simd_float3x3.self) }
        }

        delegate?.cameraService(self, didOutput: pb, intrinsics: intrinsics, timestamp: pts)
    }
}
