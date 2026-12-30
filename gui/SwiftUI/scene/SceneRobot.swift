// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit

/// The model of the scene's station.
struct SceneStation {
  let root: SCNNode
  let body: RobotNodes
}

/// The robot's model standing in the scene, posed by [`ScenePose`].
@MainActor enum SceneRobot {
  /// Reads the model off the thread that draws, and puts it in `place` once it
  /// is there. `then` gets the model, and the meshes it was read from.
  static func show(_ description: URL, station: URL?, in place: SCNNode, dark: Bool,
                   library: URL, then redraw: @escaping @MainActor (_ model: MechanicsRig, _ mesh: RobotMesh) -> Void) {
    Task {
      let mesh = await read(description, station: station, library: library)
      guard let mesh, let rig = try? stand(mesh, in: place, dark: dark, library: library)
      else { return }
      redraw(rig, mesh)
    }
  }

  static func read(_ description: URL, station: URL?, library: URL) async -> RobotMesh? {
    try? await Task.detached { try RobotMesh.read(description, station: station, library: library) }.value
  }

  @discardableResult
  static func stand(_ mesh: RobotMesh, in place: SCNNode, dark: Bool,
                    library: URL) throws -> MechanicsRig {
    let rig = try MechanicsRig(mesh: mesh, dark: dark, library: library)
    dress(rig.root)
    place.addChildNode(rig.root)
    return rig
  }

  /// The station's mesh, which lies in the frame of its description, at `dock`
  /// ([x, y, yaw]).
  static func station(_ mesh: RobotMesh.Half, fittedAtStart: Set<String>, dock: [Double]) -> SceneStation {
    let body = RobotNodes(mesh, fittedAtStart: fittedAtStart, accent: .white, artwork: nil)
    let root = SCNNode()
    root.name = "station"
    root.simdScale = SIMD3(repeating: 0.001)
    root.simdPosition = vec(dock[0], dock[1], 0)
    root.simdOrientation = simd_quatf(angle: Float(dock[2]), axis: SIMD3(0, 0, 1))
    for node in body.bones.values { root.addChildNode(node) }
    dress(root)
    return SceneStation(root: root, body: body)
  }

  /// A mesh of the robot's format as it stands in the scene.
  private static func dress(_ root: SCNNode) {
    root.enumerateHierarchy { node, _ in
      node.renderingOrder = SceneOrder.robot
      // The studio's softboxes: seen from one direction, as the scene is, they
      // would bleach every level face at once.
      node.geometry?.firstMaterial?.shaderModifiers?[.surface] = nil
    }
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
