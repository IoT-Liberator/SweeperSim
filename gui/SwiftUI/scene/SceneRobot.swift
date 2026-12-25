// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit

/// The robot's model standing in the house, in the neutral pose. The house is
/// painted unlit: the lights here fall on the robot alone.
@MainActor enum SceneRobot {
  private static let lit = 2

  /// Reads the model off the thread that draws, and puts it in `place` and its
  /// lights in `world` once it is there. `then` gets why a mesh file is not drawn.
  static func show(_ description: URL, in place: SCNNode, lights world: SCNNode, dark: Bool,
                   library: URL, then redraw: @escaping @MainActor (_ fault: String?) -> Void) {
    Task {
      let mesh = try? await Task.detached { try RobotMesh.read(description, library: library) }.value
      guard let mesh else { return }
      stand(mesh, in: place, lights: world, dark: dark)
      redraw(mesh.fault)
    }
  }

  static func stand(_ mesh: RobotMesh, in place: SCNNode, lights world: SCNNode, dark: Bool) {
    var accent = NSColor.controlAccentColor
    NSAppearance(named: dark ? .darkAqua : .aqua)?.performAsCurrentDrawingAppearance {
      accent = NSColor.controlAccentColor.usingColorSpace(.sRGB) ?? accent
    }
    let model = SCNNode()
    model.simdScale = vec(0.001, 0.001, 0.001)
    for node in RobotNodes(mesh.robot, accent: accent, artwork: nil).bones.values { model.addChildNode(node) }
    model.enumerateHierarchy { node, _ in
      node.categoryBitMask = lit
      node.renderingOrder = SceneOrder.robot
    }
    place.addChildNode(model)
    func light(_ kind: SCNLight.LightType, _ power: CGFloat, _ from: SIMD3<Float>) {
      let source = SCNLight()
      source.type = kind
      source.intensity = power
      source.categoryBitMask = lit
      let node = SCNNode()
      node.light = source
      node.simdOrientation = simd_quatf(from: SIMD3(0, 0, 1), to: simd_normalize(from))
      world.addChildNode(node)
    }
    light(.ambient, 520, SIMD3(0, 0, 1))
    light(.directional, 520, SIMD3(-0.4, 0.5, 0.75))
  }
}
