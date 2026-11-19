import Foundation
import Vision
import CoreVideo
import CoreGraphics

/// Recognizes European speed-limit signs (20..130 km/h) and STOP signs using Apple Vision text recognition
/// on road-side regions of interest, returning both the active speed limit and 2D bounding boxes for 3D placement.
final class SignRecognizer {
    static let validSpeedLimits: Set<Int> = [20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120, 130]

    func recognizeSigns(pixelBuffer: CVPixelBuffer,
                        orientation: CGImagePropertyOrientation = .right) -> [CameraDetection] {
        let req = VNRecognizeTextRequest()
        req.recognitionLevel = .fast
        req.usesLanguageCorrection = false
        req.minimumTextHeight = 0.022
        req.regionOfInterest = CGRect(x: 0.04, y: 0.22, width: 0.92, height: 0.62)

        let handler = VNImageRequestHandler(cvPixelBuffer: pixelBuffer, orientation: orientation, options: [:])
        try? handler.perform([req])

        var detections: [CameraDetection] = []
        let roi = req.regionOfInterest

        for obs in (req.results ?? []) {
            guard let candidate = obs.topCandidates(1).first,
                  candidate.confidence >= 0.65 else { continue }
            let raw = candidate.string.trimmingCharacters(in: .whitespacesAndNewlines).uppercased()

            let b = obs.boundingBox
            let fullVision = CGRect(
                x: roi.minX + b.minX * roi.width,
                y: roi.minY + b.minY * roi.height,
                width: b.width * roi.width,
                height: b.height * roi.height
            )
            let signBox = ObjectDetector.visionToTopLeft(fullVision).insetBy(
                dx: -fullVision.width * 0.35,
                dy: -fullVision.height * 0.45
            )

            if raw == "STOP" {
                detections.append(CameraDetection(
                    kind: .stopSign,
                    confidence: candidate.confidence,
                    normalizedTopLeftBox: signBox
                ))
            } else if let value = Int(raw), Self.validSpeedLimits.contains(value) {
                let aspect = fullVision.width / max(0.001, fullVision.height)
                guard aspect > 0.45 && aspect < 2.2 else { continue }
                let isNearRoadEdge = fullVision.midX < 0.36 || fullVision.midX > 0.64
                guard isNearRoadEdge else { continue }

                detections.append(CameraDetection(
                    kind: .speedLimit(value),
                    confidence: candidate.confidence,
                    normalizedTopLeftBox: signBox
                ))
            }
        }
        return detections
    }
}
