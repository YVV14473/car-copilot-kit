import Foundation
import SceneKit
import UIKit
import simd

/// Builds the glowing Tesla-style predicted driving corridor mesh on the road surface (`y = 0.05 m`),
/// plus crisp left/right lane-edge rails that curve with the gyroscope yaw rate.
enum PathRibbonBuilder {

    static func buildRibbonNode(worldPoints: [SIMD2<Double>],
                                egoOriginENU: SIMD2<Double>,
                                halfWidth: Double = VehicleSpec.width * 0.48,
                                hasObstacleWarning: Bool) -> SCNNode {
        let container = SCNNode()
        guard worldPoints.count >= 2 else { return container }

        var leftVerts: [SCNVector3] = []
        var rightVerts: [SCNVector3] = []
        leftVerts.reserveCapacity(worldPoints.count)
        rightVerts.reserveCapacity(worldPoints.count)

        for i in 0..<worldPoints.count {
            let p = worldPoints[i] - egoOriginENU
            let tangent: SIMD2<Double>
            if i + 1 < worldPoints.count {
                tangent = worldPoints[i + 1] - worldPoints[i]
            } else {
                tangent = worldPoints[i] - worldPoints[i - 1]
            }
            let len = simd_length(tangent)
            let dir = len > 1e-4 ? tangent / len : SIMD2<Double>(0, 1)
            // Normal to the right in ENU: (dir.y, -dir.x)
            let normalRight = SIMD2<Double>(dir.y, -dir.x)

            // Slightly taper ribbon at far distance for a clean perspective fade
            let t = Double(i) / Double(max(1, worldPoints.count - 1))
            let w = halfWidth * (1.0 - 0.14 * t)
            let lENU = p - normalRight * w
            let rENU = p + normalRight * w

            leftVerts.append(SCNVector3(Float(lENU.x), 0.04, Float(-lENU.y)))
            rightVerts.append(SCNVector3(Float(rENU.x), 0.04, Float(-rENU.y)))
        }

        // Triangle strip carpet
        var vertices: [SCNVector3] = []
        var texCoords: [CGPoint] = []
        var indices: [Int32] = []

        for i in 0..<worldPoints.count {
            let v = CGFloat(i) / CGFloat(max(1, worldPoints.count - 1))
            vertices.append(leftVerts[i])
            vertices.append(rightVerts[i])
            texCoords.append(CGPoint(x: 0, y: v))
            texCoords.append(CGPoint(x: 1, y: v))

            if i + 1 < worldPoints.count {
                let base = Int32(i * 2)
                indices.append(contentsOf: [base, base + 2, base + 1, base + 1, base + 2, base + 3])
            }
        }

        let vSource = SCNGeometrySource(vertices: vertices)
        let tSource = SCNGeometrySource(textureCoordinates: texCoords)
        let elem = SCNGeometryElement(indices: indices, primitiveType: .triangles)
        let geom = SCNGeometry(sources: [vSource, tSource], elements: [elem])

        let mat = SCNMaterial()
        mat.diffuse.contents = makeRibbonGradientTexture(warning: hasObstacleWarning)
        mat.emission.contents = makeRibbonGradientTexture(warning: hasObstacleWarning)
        mat.lightingModel = .constant
        mat.isDoubleSided = true
        mat.blendMode = .alpha
        mat.writesToDepthBuffer = false
        geom.materials = [mat]

        container.addChildNode(SCNNode(geometry: geom))
        return container
    }

    private static func makeRibbonGradientTexture(warning: Bool) -> UIImage {
        let size = CGSize(width: 128, height: 256)
        return UIGraphicsImageRenderer(size: size).image { ctx in
            let cg = ctx.cgContext
            let baseR: CGFloat = warning ? 1.0 : 0.12
            let baseG: CGFloat = warning ? 0.36 : 0.64
            let baseB: CGFloat = warning ? 0.16 : 1.0

            // Vertical distance fade (bright near car at y=0, transparent at horizon y=1)
            for y in 0..<Int(size.height) {
                let v = CGFloat(y) / size.height
                let longAlpha = pow(max(0, 1.0 - v), 1.35)
                for x in 0..<Int(size.width) {
                    let u = CGFloat(x) / size.width
                    let edgeDist = min(u, 1.0 - u)
                    // Bright glowing edge rails + soft translucent interior carpet
                    let rail = edgeDist < 0.075 ? 0.92 : (0.28 + 0.18 * (0.5 - abs(u - 0.5)))
                    let a = min(0.95, longAlpha * rail)
                    cg.setFillColor(red: baseR, green: baseG, blue: baseB, alpha: a)
                    cg.fill(CGRect(x: x, y: y, width: 1, height: 1))
                }
            }
        }
    }
}
