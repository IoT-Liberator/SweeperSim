// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit

/// The robot's model standing in the house, posed by [`ScenePose`].
@MainActor enum SceneRobot {
  /// Reads the model off the thread that draws, and puts it in `place` once it
  /// is there. `then` gets the model, and why a mesh file is not drawn.
  static func show(_ description: URL, in place: SCNNode, dark: Bool,
                   library: URL, then redraw: @escaping @MainActor (_ model: MechanicsRig, _ fault: String?) -> Void) {
    Task {
      let mesh = try? await Task.detached { try RobotMesh.read(description, library: library) }.value
      guard let mesh, let rig = try? stand(mesh, in: place, dark: dark, library: library)
      else { return }
      redraw(rig, mesh.fault)
    }
  }

  @discardableResult
  static func stand(_ mesh: RobotMesh, in place: SCNNode, dark: Bool,
                    library: URL) throws -> MechanicsRig {
    let rig = try MechanicsRig(mesh: mesh, dark: dark, library: library)
    rig.root.enumerateHierarchy { node, _ in
      node.renderingOrder = SceneOrder.robot
      // The studio's softboxes: seen from one direction, as the scene is, they
      // would bleach every level face at once.
      node.geometry?.firstMaterial?.shaderModifiers?[.surface] = nil
    }
    place.addChildNode(rig.root)
    return rig
  }

  /// The one set of lights of a scene, for the robot and the scene's drawing;
  /// flat paint is not lit. Together they leave a level white face just white:
  /// an ambient light adds to every other, whatever it is meant for.
  static func lights(in world: SCNNode) {
    func light(_ kind: SCNLight.LightType, _ power: CGFloat, _ from: SIMD3<Float>) {
      let source = SCNLight()
      source.type = kind
      source.intensity = power
      let node = SCNNode()
      node.light = source
      node.simdOrientation = simd_quatf(from: SIMD3(0, 0, 1), to: simd_normalize(from))
      world.addChildNode(node)
    }
    light(.ambient, 760, SIMD3(0, 0, 1))
    light(.directional, 280, SIMD3(-0.4, 0.5, 0.75))
  }
}
