import Foundation
import Vision
import CoreML
import CoreVideo
import CoreGraphics

/// Runs real-time object detection on the iPhone 14 Pro Neural Engine using Vision + Core ML (YOLO11n),
/// with an automatic built-in Vision human-rectangle fallback if the compiled `.mlmodelc` is absent.
final class ObjectDetector {
    private var coreMLModel: VNCoreMLModel?
    private(set) var isUsingNeuralEngineYOLO: Bool = false

    init() {
        loadBundledModel()
    }

    private func loadBundledModel() {
        let candidateNames = ["CopilotDetector", "yolo11n", "yolov8n"]
        for name in candidateNames {
            if let url = Bundle.main.url(forResource: name, withExtension: "mlmodelc") {
                let config = MLModelConfiguration()
                config.computeUnits = .all // Neural Engine + GPU + CPU
                if let mlModel = try? MLModel(contentsOf: url, configuration: config),
                   let vnModel = try? VNCoreMLModel(for: mlModel) {
                    vnModel.inputImageFeatureName = mlModel.modelDescription.inputDescriptionsByName.keys.first ?? "image"
                    self.coreMLModel = vnModel
                    self.isUsingNeuralEngineYOLO = true
                    return
                }
            }
        }
    }

    /// Synchronously detects road actors in `pixelBuffer` (call from a dedicated perception queue).
    func detect(pixelBuffer: CVPixelBuffer,
                orientation: CGImagePropertyOrientation = .right) -> [CameraDetection] {
        var results: [CameraDetection] = []

        if let vnModel = coreMLModel {
            let req = VNCoreMLRequest(model: vnModel)
            req.imageCropAndScaleOption = .scaleFill
            let handler = VNImageRequestHandler(cvPixelBuffer: pixelBuffer, orientation: orientation, options: [:])
            try? handler.perform([req])

            if let observations = req.results as? [VNRecognizedObjectObservation] {
                for obs in observations where obs.confidence >= 0.30 {
                    guard let topLabel = obs.labels.first,
                          let kind = Self.mapLabel(topLabel.identifier,
                                                   pixelBuffer: pixelBuffer,
                                                   visionBox: obs.boundingBox) else { continue }
                    let topLeftBox = Self.visionToTopLeft(obs.boundingBox)
                    results.append(CameraDetection(
                        kind: kind,
                        confidence: obs.confidence,
                        normalizedTopLeftBox: topLeftBox
                    ))
                }
            }
        } else {
            // Built-in Apple Vision pedestrian detector fallback
            let humanReq = VNDetectHumanRectanglesRequest()
            humanReq.upperBodyOnly = false
            let handler = VNImageRequestHandler(cvPixelBuffer: pixelBuffer, orientation: orientation, options: [:])
            try? handler.perform([humanReq])
            for obs in (humanReq.results ?? []) where obs.confidence >= 0.4 {
                results.append(CameraDetection(
                    kind: .person,
                    confidence: obs.confidence,
                    normalizedTopLeftBox: Self.visionToTopLeft(obs.boundingBox)
                ))
            }
        }

        return results
    }

    /// Converts Vision's bottom-left normalized rect to standard top-left normalized rect.
    static func visionToTopLeft(_ r: CGRect) -> CGRect {
        CGRect(x: r.minX,
               y: 1.0 - r.maxY,
               width: r.width,
               height: r.height)
    }

    private static func mapLabel(_ raw: String,
                                 pixelBuffer: CVPixelBuffer,
                                 visionBox: CGRect) -> ActorKind? {
        let label = raw.lowercased().trimmingCharacters(in: .whitespacesAndNewlines)
        switch label {
        case "person", "pedestrian", "0":
            return .person
        case "bicycle", "bike", "1":
            return .bicycle
        case "car", "automobile", "2":
            return .car
        case "motorcycle", "motorbike", "3":
            return .motorcycle
        case "bus", "5":
            return .bus
        case "truck", "7":
            return .truck
        case "traffic light", "9":
            return .trafficLight(estimateTrafficLightColor(pixelBuffer: pixelBuffer, visionBox: visionBox))
        case "stop sign", "11":
            return .stopSign
        default:
            return nil
        }
    }

    /// Samples upper vs lower third of a traffic-light crop to classify red / amber / green.
    private static func estimateTrafficLightColor(pixelBuffer: CVPixelBuffer,
                                                  visionBox: CGRect) -> TrafficLightState {
        CVPixelBufferLockBaseAddress(pixelBuffer, .readOnly)
        defer { CVPixelBufferUnlockBaseAddress(pixelBuffer, .readOnly) }
        guard CVPixelBufferGetPixelFormatType(pixelBuffer) == kCVPixelFormatType_32BGRA,
              let base = CVPixelBufferGetBaseAddress(pixelBuffer) else {
            return .unknown
        }
        let w = CVPixelBufferGetWidth(pixelBuffer)
        let h = CVPixelBufferGetHeight(pixelBuffer)
        let bpr = CVPixelBufferGetBytesPerRow(pixelBuffer)
        let rect = visionToTopLeft(visionBox)
        let x0 = max(0, min(w - 1, Int(rect.minX * CGFloat(w))))
        let x1 = max(x0 + 1, min(w, Int(rect.maxX * CGFloat(w))))
        let y0 = max(0, min(h - 1, Int(rect.minY * CGFloat(h))))
        let y1 = max(y0 + 1, min(h, Int(rect.maxY * CGFloat(h))))

        var redScore = 0, greenScore = 0, amberScore = 0
        let ptr = base.assumingMemoryBound(to: UInt8.self)
        for y in stride(from: y0, to: y1, by: 2) {
            let row = ptr + y * bpr
            for x in stride(from: x0, to: x1, by: 2) {
                let b = Int(row[x * 4])
                let g = Int(row[x * 4 + 1])
                let r = Int(row[x * 4 + 2])
                if r > 185 && r > g + 55 && r > b + 70 { redScore += 1 }
                else if g > 175 && g > r + 35 && g > b + 40 { greenScore += 1 }
                else if r > 190 && g > 140 && b < 90 { amberScore += 1 }
            }
        }
        let best = max(redScore, max(greenScore, amberScore))
        guard best >= 4 else { return .unknown }
        if best == redScore { return .red }
        if best == greenScore { return .green }
        return .amber
    }
}
