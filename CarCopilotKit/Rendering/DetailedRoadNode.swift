import Foundation
import SceneKit
import UIKit

/// Renders a high-detail close-up 3D road corridor (asphalt lane bed, dashed lane dividers,
/// solid edge lines, 3D curbs, and roadside trees) directly beneath the Peugeot 3008.
///
/// Why this is needed:
/// Outside a handful of US/EU city centres with Apple's "Detailed City Experience", Apple Maps 3D
/// draws only a low-detail flat strip for the road and clamps camera zoom to ~80 m.
/// This node provides crisp close-up Tesla-FSD road detail at 11-20 m camera distance, scrolling
/// by the exact physical distance traveled (`distanceTraveledMeters`) so markings and trees are
/// 100% stationary when stopped and move at 1:1 ground speed when driving.
final class DetailedRoadNode: SCNNode {
    private let scrollingContainer = SCNNode()
    private let dashPeriod: Float = 8.0      // 3.0 m dash + 5.0 m gap
    private let treePeriod: Float = 24.0     // roadside tree every 24 m

    private var dashElements: [(node: SCNNode, baseZ: Float)] = []
    private var treeElements: [(node: SCNNode, baseZ: Float)] = []

    override init() {
        super.init()
        self.name = "detailed_road_corridor"
        buildRoadCorridor()
    }

    required init?(coder: NSCoder) {
        fatalError("init(coder:) has not been implemented")
    }

    private func buildRoadCorridor() {
        // 1) Semi-translucent dark asphalt 3-lane road bed (width 11.5 m, length 130 m)
        // Blended over Apple Maps so map context remains visible on the sides while the road
        // under the car has high-contrast close-up detail.
        let roadWidth: CGFloat = 11.5
        let roadLength: CGFloat = 130.0
        let roadPlane = SCNPlane(width: roadWidth, height: roadLength)
        let roadMat = SCNMaterial()
        roadMat.diffuse.contents = UIColor(red: 0.09, green: 0.11, blue: 0.14, alpha: 0.78)
        roadMat.lightingModel = .constant
        roadMat.writesToDepthBuffer = false
        roadPlane.materials = [roadMat]

        let roadBedNode = SCNNode(geometry: roadPlane)
        roadBedNode.eulerAngles.x = -.pi / 2
        roadBedNode.position = SCNVector3(0, 0.005, -42)
        roadBedNode.renderingOrder = -10
        addChildNode(roadBedNode)

        // 2) Solid outer road edge lines (left & right at x = ±5.4 m) + subtle curbstones (x = ±5.75 m)
        let edgeMat = SCNMaterial()
        edgeMat.diffuse.contents = UIColor(white: 0.85, alpha: 0.85)
        edgeMat.emission.contents = UIColor(white: 0.35, alpha: 1)
        edgeMat.lightingModel = .constant

        let curbMat = SCNMaterial()
        curbMat.diffuse.contents = UIColor(red: 0.22, green: 0.25, blue: 0.30, alpha: 0.9)
        curbMat.lightingModel = .physicallyBased

        for side: Float in [-1, 1] {
            let edgeBox = SCNBox(width: 0.16, height: 0.015, length: roadLength, chamferRadius: 0)
            edgeBox.materials = [edgeMat]
            let edgeNode = SCNNode(geometry: edgeBox)
            edgeNode.position = SCNVector3(side * 5.35, 0.015, -42)
            addChildNode(edgeNode)

            let curbBox = SCNBox(width: 0.35, height: 0.14, length: roadLength, chamferRadius: 0.03)
            curbBox.materials = [curbMat]
            let curbNode = SCNNode(geometry: curbBox)
            curbNode.position = SCNVector3(side * 5.75, 0.07, -42)
            addChildNode(curbNode)
        }

        addChildNode(scrollingContainer)

        // 3) Dashed lane divider lines for the ego lane (x = ±1.80 m)
        let dashGeom = SCNBox(width: 0.14, height: 0.018, length: 3.0, chamferRadius: 0.01)
        let dashMat = SCNMaterial()
        dashMat.diffuse.contents = UIColor(white: 0.92, alpha: 0.92)
        dashMat.emission.contents = UIColor(white: 0.45, alpha: 1)
        dashMat.lightingModel = .constant
        dashGeom.materials = [dashMat]

        for laneX: Float in [-1.80, 1.80] {
            for i in -2..<14 {
                let baseZ = -Float(i) * dashPeriod
                let dNode = SCNNode(geometry: dashGeom)
                dNode.position = SCNVector3(laneX, 0.018, baseZ)
                scrollingContainer.addChildNode(dNode)
                dashElements.append((dNode, baseZ))
            }
        }

        // 4) Stylized 3D roadside trees on both sidewalks (x = ±7.4 m) so even in areas without
        // Apple Maps Detailed City Experience, the boulevard has 3D trees anchored to the ground.
        for side: Float in [-1, 1] {
            for i in -1..<5 {
                let baseZ = -Float(i) * treePeriod - (side > 0 ? 6.0 : 18.0)
                let tree = Self.makeStylizedTreeNode()
                tree.position = SCNVector3(side * 7.4, 0, baseZ)
                scrollingContainer.addChildNode(tree)
                treeElements.append((tree, baseZ))
            }
        }
    }

    /// Scrolls the lane markings and roadside trees backward by `distanceTraveled` (in metres).
    /// When the car is stationary (`distanceTraveled` constant), nothing moves.
    func update(distanceTraveled: Double) {
        let dashShift = Float(fmod(distanceTraveled, Double(dashPeriod)))
        for item in dashElements {
            item.node.position.z = item.baseZ + dashShift
        }

        let treeShift = Float(fmod(distanceTraveled, Double(treePeriod)))
        for item in treeElements {
            item.node.position.z = item.baseZ + treeShift
        }
    }

    private static func makeStylizedTreeNode() -> SCNNode {
        let root = SCNNode()

        let trunk = SCNCylinder(radius: 0.11, height: 1.8)
        let trunkMat = SCNMaterial()
        trunkMat.diffuse.contents = UIColor(red: 0.30, green: 0.24, blue: 0.20, alpha: 0.92)
        trunk.materials = [trunkMat]
        let trunkNode = SCNNode(geometry: trunk)
        trunkNode.position = SCNVector3(0, 0.9, 0)
        root.addChildNode(trunkNode)

        let canopyMat = SCNMaterial()
        canopyMat.diffuse.contents = UIColor(red: 0.16, green: 0.36, blue: 0.24, alpha: 0.88)
        canopyMat.lightingModel = .physicallyBased
        canopyMat.roughness.contents = 0.7

        let lowerCanopy = SCNSphere(radius: 1.15)
        lowerCanopy.segmentCount = 14
        lowerCanopy.materials = [canopyMat]
        let lowerNode = SCNNode(geometry: lowerCanopy)
        lowerNode.position = SCNVector3(0, 2.35, 0)
        lowerNode.scale = SCNVector3(1.0, 1.15, 1.0)
        root.addChildNode(lowerNode)

        let upperCanopy = SCNSphere(radius: 0.82)
        upperCanopy.segmentCount = 12
        upperCanopy.materials = [canopyMat]
        let upperNode = SCNNode(geometry: upperCanopy)
        upperNode.position = SCNVector3(0, 3.35, 0)
        root.addChildNode(upperNode)

        return root
    }
}
