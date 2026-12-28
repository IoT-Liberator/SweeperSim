// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit

/// The robot's model standing in the house, posed by [`ScenePose`]. The house's
/// paint is unlit: the lights here fall on the robot alone.
@MainActor enum SceneRobot {
  private static let lit = 2

  /// Reads the model off the thread that draws, and puts it in `place` and its
  /// lights in `world` once it is there. `then` gets the model, and why a mesh file is not drawn.
  static func show(_ description: URL, in place: SCNNode, lights world: SCNNode, dark: Bool,
                   library: URL, then redraw: @escaping @MainActor (_ model: MechanicsRig, _ fault: String?) -> Void) {
    Task {
      let mesh = try? await Task.detached { try RobotMesh.read(description, library: library) }.value
      guard let mesh, let rig = try? stand(mesh, in: place, lights: world, dark: dark, library: library)
      else { return }
      redraw(rig, mesh.fault)
    }
  }

  @discardableResult
  static func stand(_ mesh: RobotMesh, in place: SCNNode, lights world: SCNNode, dark: Bool,
                    library: URL) throws -> MechanicsRig {
    let rig = try MechanicsRig(mesh: mesh, dark: dark, library: library)
    rig.root.enumerateHierarchy { node, _ in
      node.categoryBitMask = lit
      node.renderingOrder = SceneOrder.robot
    }
    place.addChildNode(rig.root)
    lights(lit, in: world)
    return rig
  }

  /// The studio's two lights on the nodes of `category`.
  static func lights(_ category: Int, in world: SCNNode) {
    func light(_ kind: SCNLight.LightType, _ power: CGFloat, _ from: SIMD3<Float>) {
      let source = SCNLight()
      source.type = kind
      source.intensity = power
      source.categoryBitMask = category
      let node = SCNNode()
      node.light = source
      node.simdOrientation = simd_quatf(from: SIMD3(0, 0, 1), to: simd_normalize(from))
      world.addChildNode(node)
    }
    light(.ambient, 520, SIMD3(0, 0, 1))
    light(.directional, 520, SIMD3(-0.4, 0.5, 0.75))
  }
}
