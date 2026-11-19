import Foundation
import SceneKit
import UIKit

/// Builds and updates 3D SceneKit nodes for the ego Peugeot 3008 (from `Peugeot_3008.usdz`)
/// and for every surrounding road actor (pedestrians with walking animation, vehicles, bikes, 3D traffic signs).
enum ActorNodeFactory {

    // MARK: - Ego Peugeot 3008 (2017)

    static func makePeugeot3008Node() -> SCNNode {
        let container = SCNNode()
        container.name = "ego_peugeot_3008"

        // Soft ground contact shadow beneath the car
        let shadowPlane = SCNPlane(width: CGFloat(VehicleSpec.width * 1.18),
                                   height: CGFloat(VehicleSpec.length * 1.12))
        shadowPlane.cornerRadius = 0.7
        let shadowMat = SCNMaterial()
        shadowMat.diffuse.contents = UIColor.black.withAlphaComponent(0.42)
        shadowMat.lightingModel = .constant
        shadowMat.writesToDepthBuffer = false
        shadowPlane.materials = [shadowMat]
        let shadowNode = SCNNode(geometry: shadowPlane)
        shadowNode.eulerAngles.x = -.pi / 2
        shadowNode.position = SCNVector3(0, 0.015, 0)
        container.addChildNode(shadowNode)

        if let url = Bundle.main.url(forResource: "Peugeot_3008", withExtension: "usdz"),
           let scene = try? SCNScene(url: url, options: [.checkConsistency: false]) {
            let modelRoot = SCNNode()
            for child in scene.rootNode.childNodes {
                modelRoot.addChildNode(child.clone())
            }

            let (minB, maxB) = modelRoot.boundingBox
            let rawExtentX = Double(maxB.x - minB.x)
            let rawExtentY = Double(maxB.y - minB.y)
            let rawExtentZ = Double(maxB.z - minB.z)
            let rawLength = max(rawExtentZ, rawExtentX)

            if rawLength > 1e-3 && rawExtentY > 1e-3 {
                let scale = Float(VehicleSpec.length / rawLength)
                let midX = (minB.x + maxB.x) * 0.5
                let midZ = (minB.z + maxB.z) * 0.5

                // In Peugeot_3008.usdz:
                // +Y is up (tires at minB.y), +Z is front (grille/optic_av at +Z, lights_ar at -Z).
                // In our SceneKit world frame, local forward is -Z, so rotate 180 deg around Y.
                let pivotWrapper = SCNNode()
                modelRoot.position = SCNVector3(-midX, -minB.y, -midZ)
                pivotWrapper.addChildNode(modelRoot)
                pivotWrapper.scale = SCNVector3(scale, scale, scale)
                pivotWrapper.eulerAngles.y = .pi
                pivotWrapper.name = "peugeot_mesh"
                container.addChildNode(pivotWrapper)
                return container
            }
        }

        // Fallback procedural SUV if USDZ resource is missing in a unit-test bundle
        container.addChildNode(makeCarNode(isEgo: true))
        return container
    }

    // MARK: - Dynamic Actor Nodes

    static func makeNode(for kind: ActorKind) -> SCNNode {
        switch kind {
        case .person:
            return makePedestrianNode()
        case .bicycle:
            return makeBikeNode(isMotorcycle: false)
        case .motorcycle:
            return makeBikeNode(isMotorcycle: true)
        case .car:
            return makeCarNode(isEgo: false)
        case .truck:
            return makeTruckNode(isBus: false)
        case .bus:
            return makeTruckNode(isBus: true)
        case .speedLimit(let kmh):
            return makeSpeedLimitSignNode(kmh: kmh)
        case .stopSign:
            return makeStopSignNode()
        case .trafficLight(let state):
            return makeTrafficLightNode(state: state)
        }
    }

    // MARK: - Pedestrian with articulated walking animation

    static func makePedestrianNode() -> SCNNode {
        let root = SCNNode()
        root.name = "pedestrian"

        let mat = teslaActorMaterial(color: UIColor(white: 0.92, alpha: 0.96),
                                     emission: UIColor(red: 0.22, green: 0.32, blue: 0.45, alpha: 1))

        // Torso
        let torso = SCNNode(geometry: SCNCapsule(capRadius: 0.16, height: 0.68))
        torso.geometry?.materials = [mat]
        torso.position = SCNVector3(0, 1.05, 0)
        root.addChildNode(torso)

        // Head
        let head = SCNNode(geometry: SCNSphere(radius: 0.14))
        head.geometry?.materials = [mat]
        head.position = SCNVector3(0, 1.54, 0)
        root.addChildNode(head)

        // Left & right legs pivoted at hip (y = 0.78)
        let leftHip = SCNNode()
        leftHip.name = "leftHip"
        leftHip.position = SCNVector3(-0.09, 0.78, 0)
        let leftLeg = SCNNode(geometry: SCNCapsule(capRadius: 0.065, height: 0.78))
        leftLeg.geometry?.materials = [mat]
        leftLeg.position = SCNVector3(0, -0.37, 0)
        leftHip.addChildNode(leftLeg)
        root.addChildNode(leftHip)

        let rightHip = SCNNode()
        rightHip.name = "rightHip"
        rightHip.position = SCNVector3(0.09, 0.78, 0)
        let rightLeg = SCNNode(geometry: SCNCapsule(capRadius: 0.065, height: 0.78))
        rightLeg.geometry?.materials = [mat]
        rightLeg.position = SCNVector3(0, -0.37, 0)
        rightHip.addChildNode(rightLeg)
        root.addChildNode(rightHip)

        // Left & right arms pivoted at shoulder (y = 1.32)
        let leftShoulder = SCNNode()
        leftShoulder.name = "leftShoulder"
        leftShoulder.position = SCNVector3(-0.22, 1.32, 0)
        let leftArm = SCNNode(geometry: SCNCapsule(capRadius: 0.05, height: 0.58))
        leftArm.geometry?.materials = [mat]
        leftArm.position = SCNVector3(0, -0.25, 0)
        leftShoulder.addChildNode(leftArm)
        root.addChildNode(leftShoulder)

        let rightShoulder = SCNNode()
        rightShoulder.name = "rightShoulder"
        rightShoulder.position = SCNVector3(0.22, 1.32, 0)
        let rightArm = SCNNode(geometry: SCNCapsule(capRadius: 0.05, height: 0.58))
        rightArm.geometry?.materials = [mat]
        rightArm.position = SCNVector3(0, -0.25, 0)
        rightShoulder.addChildNode(rightArm)
        root.addChildNode(rightShoulder)

        return root
    }

    /// Animates pedestrian limb swing based on ground walking speed and clock time.
    static func updatePedestrianWalkPose(node: SCNNode, speedMPS: Double, time: TimeInterval, seed: Int) {
        let walkFactor = Float(min(1.0, max(0.18, speedMPS / 1.35)))
        let phase = Float(time * 6.2) + Float(seed) * 1.7
        let swing = sin(phase) * 0.52 * walkFactor

        node.childNode(withName: "leftHip", recursively: false)?.eulerAngles.x = swing
        node.childNode(withName: "rightHip", recursively: false)?.eulerAngles.x = -swing
        node.childNode(withName: "leftShoulder", recursively: false)?.eulerAngles.x = -swing * 0.7
        node.childNode(withName: "rightShoulder", recursively: false)?.eulerAngles.x = swing * 0.7
    }

    // MARK: - Surrounding Vehicles

    static func makeCarNode(isEgo: Bool) -> SCNNode {
        let root = SCNNode()
        let bodyColor = isEgo
            ? UIColor(red: 0.88, green: 0.91, blue: 0.96, alpha: 1)
            : UIColor(red: 0.75, green: 0.80, blue: 0.88, alpha: 0.94)
        let bodyMat = teslaActorMaterial(color: bodyColor,
                                         emission: UIColor(red: 0.08, green: 0.11, blue: 0.16, alpha: 1))

        let lowerBox = SCNBox(width: 1.82, height: 0.68, length: 4.35, chamferRadius: 0.18)
        lowerBox.materials = [bodyMat]
        let lowerNode = SCNNode(geometry: lowerBox)
        lowerNode.position = SCNVector3(0, 0.52, 0)
        root.addChildNode(lowerNode)

        let cabinBox = SCNBox(width: 1.56, height: 0.58, length: 2.35, chamferRadius: 0.22)
        let glassMat = teslaActorMaterial(color: UIColor(red: 0.42, green: 0.48, blue: 0.58, alpha: 0.92),
                                          emission: .black)
        cabinBox.materials = [glassMat]
        let cabinNode = SCNNode(geometry: cabinBox)
        cabinNode.position = SCNVector3(0, 1.05, 0.15)
        root.addChildNode(cabinNode)

        // Tail lights (at +Z, since forward is -Z)
        let tailMat = SCNMaterial()
        tailMat.diffuse.contents = UIColor.systemRed
        tailMat.emission.contents = UIColor.systemRed
        for x: Float in [-0.66, 0.66] {
            let lamp = SCNNode(geometry: SCNBox(width: 0.34, height: 0.12, length: 0.06, chamferRadius: 0.02))
            lamp.geometry?.materials = [tailMat]
            lamp.position = SCNVector3(x, 0.66, 2.16)
            root.addChildNode(lamp)
        }

        return root
    }

    static func makeTruckNode(isBus: Bool) -> SCNNode {
        let root = SCNNode()
        let mat = teslaActorMaterial(color: UIColor(red: 0.70, green: 0.76, blue: 0.84, alpha: 0.93),
                                     emission: UIColor(red: 0.07, green: 0.10, blue: 0.14, alpha: 1))
        let len: CGFloat = isBus ? 9.5 : 6.8
        let h: CGFloat = isBus ? 2.9 : 2.75
        let cargo = SCNBox(width: 2.35, height: h, length: len, chamferRadius: 0.18)
        cargo.materials = [mat]
        let cargoNode = SCNNode(geometry: cargo)
        cargoNode.position = SCNVector3(0, Float(h * 0.5) + 0.25, 0)
        root.addChildNode(cargoNode)
        return root
    }

    static func makeBikeNode(isMotorcycle: Bool) -> SCNNode {
        let root = SCNNode()
        let mat = teslaActorMaterial(color: UIColor(red: 0.55, green: 0.86, blue: 1.0, alpha: 0.95),
                                     emission: UIColor(red: 0.10, green: 0.26, blue: 0.38, alpha: 1))
        let frame = SCNBox(width: isMotorcycle ? 0.55 : 0.28,
                           height: 0.95,
                           length: isMotorcycle ? 2.05 : 1.72,
                           chamferRadius: 0.12)
        frame.materials = [mat]
        let frameNode = SCNNode(geometry: frame)
        frameNode.position = SCNVector3(0, 0.58, 0)
        root.addChildNode(frameNode)

        let rider = SCNCapsule(capRadius: 0.16, height: 0.85)
        rider.materials = [mat]
        let riderNode = SCNNode(geometry: rider)
        riderNode.position = SCNVector3(0, 1.22, 0.08)
        riderNode.eulerAngles.x = -0.22
        root.addChildNode(riderNode)
        return root
    }

    // MARK: - 3D Roadside Traffic Signs & Traffic Lights

    static func makeSpeedLimitSignNode(kmh: Int) -> SCNNode {
        let root = SCNNode()
        root.addChildNode(makeSignPole(height: 2.1))

        let disc = SCNCylinder(radius: 0.38, height: 0.04)
        let faceMat = SCNMaterial()
        faceMat.diffuse.contents = renderSpeedLimitTexture(kmh: kmh)
        faceMat.lightingModel = .constant
        let edgeMat = SCNMaterial()
        edgeMat.diffuse.contents = UIColor.white
        disc.materials = [edgeMat, faceMat, faceMat]

        let discNode = SCNNode(geometry: disc)
        discNode.eulerAngles.x = .pi / 2
        discNode.position = SCNVector3(0, 2.2, 0)
        root.addChildNode(discNode)
        return root
    }

    static func makeStopSignNode() -> SCNNode {
        let root = SCNNode()
        root.addChildNode(makeSignPole(height: 2.1))

        let plate = SCNCylinder(radius: 0.40, height: 0.04)
        let faceMat = SCNMaterial()
        faceMat.diffuse.contents = renderStopTexture()
        faceMat.lightingModel = .constant
        plate.materials = [faceMat]

        let plateNode = SCNNode(geometry: plate)
        plateNode.eulerAngles.x = .pi / 2
        plateNode.position = SCNVector3(0, 2.2, 0)
        root.addChildNode(plateNode)
        return root
    }

    static func makeTrafficLightNode(state: TrafficLightState) -> SCNNode {
        let root = SCNNode()
        root.addChildNode(makeSignPole(height: 2.6))

        let box = SCNBox(width: 0.34, height: 0.86, length: 0.24, chamferRadius: 0.06)
        let darkMat = SCNMaterial()
        darkMat.diffuse.contents = UIColor(white: 0.14, alpha: 1)
        box.materials = [darkMat]
        let boxNode = SCNNode(geometry: box)
        boxNode.position = SCNVector3(0, 2.85, 0)
        root.addChildNode(boxNode)

        let states: [(TrafficLightState, UIColor, Float)] = [
            (.red, .systemRed, 3.10),
            (.amber, .systemYellow, 2.85),
            (.green, .systemGreen, 2.60)
        ]
        for (lampState, color, y) in states {
            let active = (state == lampState) || (state == .unknown && lampState == .green)
            let lamp = SCNSphere(radius: 0.09)
            let mat = SCNMaterial()
            mat.diffuse.contents = active ? color : color.withAlphaComponent(0.22)
            mat.emission.contents = active ? color : UIColor.black
            lamp.materials = [mat]
            let lampNode = SCNNode(geometry: lamp)
            lampNode.position = SCNVector3(0, y, 0.11)
            root.addChildNode(lampNode)
        }
        return root
    }

    private static func makeSignPole(height: CGFloat) -> SCNNode {
        let pole = SCNCylinder(radius: 0.035, height: height)
        let mat = SCNMaterial()
        mat.diffuse.contents = UIColor(white: 0.65, alpha: 1)
        mat.metalness.contents = 0.7
        pole.materials = [mat]
        let node = SCNNode(geometry: pole)
        node.position = SCNVector3(0, Float(height * 0.5), 0)
        return node
    }

    private static func teslaActorMaterial(color: UIColor, emission: UIColor) -> SCNMaterial {
        let m = SCNMaterial()
        m.lightingModel = .physicallyBased
        m.diffuse.contents = color
        m.roughness.contents = 0.38
        m.metalness.contents = 0.15
        m.emission.contents = emission
        return m
    }

    private static func renderSpeedLimitTexture(kmh: Int) -> UIImage {
        let size = CGSize(width: 256, height: 256)
        return UIGraphicsImageRenderer(size: size).image { ctx in
            let rect = CGRect(origin: .zero, size: size)
            UIColor.white.setFill()
            ctx.cgContext.fillEllipse(in: rect.insetBy(dx: 4, dy: 4))

            UIColor(red: 0.88, green: 0.11, blue: 0.14, alpha: 1).setStroke()
            ctx.cgContext.setLineWidth(28)
            ctx.cgContext.strokeEllipse(in: rect.insetBy(dx: 20, dy: 20))

            let text = "\(kmh)" as NSString
            let fontSize: CGFloat = kmh >= 100 ? 82 : 98
            let attrs: [NSAttributedString.Key: Any] = [
                .font: UIFont.systemFont(ofSize: fontSize, weight: .black),
                .foregroundColor: UIColor.black
            ]
            let tSize = text.size(withAttributes: attrs)
            let tRect = CGRect(x: (size.width - tSize.width) * 0.5,
                               y: (size.height - tSize.height) * 0.5,
                               width: tSize.width,
                               height: tSize.height)
            text.draw(in: tRect, withAttributes: attrs)
        }
    }

    private static func renderStopTexture() -> UIImage {
        let size = CGSize(width: 256, height: 256)
        return UIGraphicsImageRenderer(size: size).image { ctx in
            let rect = CGRect(origin: .zero, size: size)
            UIColor(red: 0.86, green: 0.10, blue: 0.13, alpha: 1).setFill()
            ctx.cgContext.fillEllipse(in: rect.insetBy(dx: 6, dy: 6))
            UIColor.white.setStroke()
            ctx.cgContext.setLineWidth(10)
            ctx.cgContext.strokeEllipse(in: rect.insetBy(dx: 12, dy: 12))

            let text = "STOP" as NSString
            let attrs: [NSAttributedString.Key: Any] = [
                .font: UIFont.systemFont(ofSize: 72, weight: .black),
                .foregroundColor: UIColor.white
            ]
            let tSize = text.size(withAttributes: attrs)
            text.draw(at: CGPoint(x: (size.width - tSize.width) * 0.5,
                                  y: (size.height - tSize.height) * 0.5),
                      withAttributes: attrs)
        }
    }
}
