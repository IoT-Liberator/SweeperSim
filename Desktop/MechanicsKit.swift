// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

/// The model builders work in millimetres. Each moving assembly is attached
/// to the corresponding SDF link or collision, whose native units are metres.
@MainActor struct MechanicsKit {
  typealias V = SIMD3<Float>
  let nodes: [String: SCNNode]
  let chassis, front, rear: SCNNode
  let cap, turret: SCNNode?
  let radius, half, centre: Float  // shell radius and height in metres, half arc in radians
  let headRadius, capRadius, capThickness: Float  // metres
  let tyreScale, casterScale: V
  let roller: V
  let width, diameter: Float
  let sides: [V]
  let sweep: Float

  @discardableResult
  func mm(_ parent: SCNNode, _ at: V = .zero, _ name: String = "") -> SCNNode {
    let root = SCNNode()
    root.simdScale = V(repeating: 0.001)
    root.simdPosition = at * 0.001
    if !name.isEmpty { root.name = name }
    parent.addChildNode(root)
    return root
  }

  func wheels(dark: Bool = false) {
    S50Underside.wheels(self, dark: dark)
  }

  func guardFrame(dark: Bool = false) {
    let frame = mm(chassis, V(roller.x, roller.y, 0), "roller_guard")
    frame.simdScale *= V(diameter / 42, width / 168, roller.z / 12)
    S50Underside.brushFrame(frame, dark: dark)
  }

  func side(_ index: Int) -> SCNNode {
    let position = sides[index]
    let brush = mm(chassis, position, "side_brush")
    let arms = S50Underside.sideBrush(radius: sweep, height: position.z)
    brush.addChildNode(arms)
    return brush
  }

  func mainBrush(for model: MechanicsModel) -> SCNNode {
    let main = mm(chassis, roller, "main_brush")
    main.addChildNode(S50Underside.mainBrush(half: width / 2, radius: diameter / 2,
      z: roller.z, model: model))
    return main
  }
}
