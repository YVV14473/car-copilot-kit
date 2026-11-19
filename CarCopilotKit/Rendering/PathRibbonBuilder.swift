import Foundation
import SceneKit
import UIKit
import simd

/// Builds the glowing Tesla-style predicted driving corridor mesh in car-local coordinates (`y = 0.04 m`).
///
/// Performance design:
/// - Both gradient textures (normal cyan and warning orange) are rendered ONCE at startup using `CGGradient`
///   and cached in static `SCNMaterial` instances (zero texture allocations during driving).
/// - Because the ribbon is built in car-local coordinates (`x` = right, `-z` = forward) and attached to
///   the car-aligned node, its geometry only needs to be updated when curvature changes.
enum PathRibbonBuilder {

    private static let normalMaterial: SCNMaterial = makeMaterial(warning: false)
    private static let warningMaterial: SCNMaterial = makeMaterial(warning: true)

    static func buildLocalRibbonGeometry(localPoints: [SIMD2<Double>],
                                         halfWidth: Double = VehicleSpec.width * 0.48,
                                         hasObstacleWarning: Bool) -> SCNGeometry? {
        guard localPoints.count >= 2 else { return nil }

        let count = localPoints.count
        var vertices: [SCNVector3] = []
        var texCoords: [CGPoint] = []
        var indices: [Int32] = []
        vertices.reserveCapacity(count * 2)
        texCoords.reserveCapacity(count * 2)
        indices.reserveCapacity((count - 1) * 6)

        for i in 0..<count {
            let p = localPoints[i]
            let tangent: SIMD2<Double>
            if i + 1 < count {
                tangent = localPoints[i + 1] - localPoints[i]
            } else {
                tangent = localPoints[i] - localPoints[i - 1]
            }
            let len = simd_length(tangent)
            let dir = len > 1e-4 ? tangent / len : SIMD2<Double>(0, 1)
            let normalRight = SIMD2<Double>(dir.y, -dir.x)

            let t = Double(i) / Double(max(1, count - 1))
            let w = halfWidth * (1.0 - 0.14 * t)
            let l = p - normalRight * w
            let r = p + normalRight * w

            vertices.append(SCNVector3(Float(l.x), 0.04, Float(-l.y)))
            vertices.append(SCNVector3(Float(r.x), 0.04, Float(-r.y)))

            let v = CGFloat(t)
            texCoords.append(CGPoint(x: 0, y: v))
            texCoords.append(CGPoint(x: 1, y: v))

            if i + 1 < count {
                let base = Int32(i * 2)
                indices.append(contentsOf: [base, base + 2, base + 1, base + 1, base + 2, base + 3])
            }
        }

        let vSource = SCNGeometrySource(vertices: vertices)
        let tSource = SCNGeometrySource(textureCoordinates: texCoords)
        let elem = SCNGeometryElement(indices: indices, primitiveType: .triangles)
        let geom = SCNGeometry(sources: [vSource, tSource], elements: [elem])
        geom.materials = [hasObstacleWarning ? warningMaterial : normalMaterial]
        return geom
    }

    private static func makeMaterial(warning: Bool) -> SCNMaterial {
        let img = makeRibbonGradientTexture(warning: warning)
        let mat = SCNMaterial()
        mat.diffuse.contents = img
        mat.emission.contents = img
        mat.lightingModel = .constant
        mat.isDoubleSided = true
        mat.blendMode = .alpha
        mat.writesToDepthBuffer = false
        return mat
    }

    private static func makeRibbonGradientTexture(warning: Bool) -> UIImage {
        let width = 64
        let height = 128
        let baseR: UInt8 = warning ? 255 : 30
        let baseG: UInt8 = warning ? 92 : 165
        let baseB: UInt8 = warning ? 40 : 255

        var pixels = [UInt8](repeating: 0, count: width * height * 4)
        for y in 0..<height {
            let v = Double(y) / Double(height - 1)
            let longAlpha = pow(max(0.0, 1.0 - v), 1.35)
            for x in 0..<width {
                let u = Double(x) / Double(width - 1)
                let edgeDist = min(u, 1.0 - u)
                let rail = edgeDist < 0.085 ? 0.92 : (0.26 + 0.16 * (0.5 - abs(u - 0.5)))
                let a = UInt8(max(0.0, min(255.0, longAlpha * rail * 255.0)))
                let idx = (y * width + x) * 4
                // Premultiplied RGBA
                pixels[idx]     = UInt8((Int(baseR) * Int(a)) / 255)
                pixels[idx + 1] = UInt8((Int(baseG) * Int(a)) / 255)
                pixels[idx + 2] = UInt8((Int(baseB) * Int(a)) / 255)
                pixels[idx + 3] = a
            }
        }

        let colorSpace = CGColorSpaceCreateDeviceRGB()
        let bitmapInfo = CGBitmapInfo(rawValue: CGImageAlphaInfo.premultipliedLast.rawValue)
        guard let provider = CGDataProvider(data: Data(pixels) as CFData),
              let cgImg = CGImage(width: width,
                                  height: height,
                                  bitsPerComponent: 8,
                                  bitsPerPixel: 32,
                                  bytesPerRow: width * 4,
                                  space: colorSpace,
                                  bitmapInfo: bitmapInfo,
                                  provider: provider,
                                  decode: nil,
                                  shouldInterpolate: true,
                                  intent: .defaultIntent) else {
            return UIImage()
        }
        return UIImage(cgImage: cgImg)
    }
}
