// SPDX-License-Identifier: Apache-2.0
// Independent SceneKit reference for offscreen checks and export only.
// The joint model built directly from the SDF link hierarchy, apart from the app's.
import AppKit
import SceneKit
import simd

private typealias V = SIMD3<Float>
private let up = V(0, 0, 1)
private let axle = V(0, 1, 0)

private func transform(_ offset: V, _ turn: simd_quatf = simd_quatf(angle: 0, axis: up)) -> simd_float4x4 {
  var t = simd_float4x4(turn)
  t.columns.3 = SIMD4(offset, 1)
  return t
}

@MainActor final class MechanicsReference {
  private let rig: MechanicsRig
  private var root: SCNNode { rig.root }
  private var scanner: SCNNode? { rig.scanner }
  private var modelID: MechanicsModel { rig.modelID }
  private var glowing: Bool { rig.glowing }
  private var last: PhysicsV1?
  private var joints = [Joint]()

  private struct Joint {
    let node: SCNNode
    let field: KeyPath<PhysicsV1, Double>
    let axis: V
    let slide: Bool
    let parentToJoint, jointToChild: simd_float4x4

    func apply(_ value: Double) {
      let motion = slide
        ? transform(axis * Float(value))
        : simd_float4x4(simd_quatf(angle: Float(value.remainder(dividingBy: 2 * .pi)), axis: axis))
      node.simdTransform = parentToJoint * motion * jointToChild
    }
  }

  private static let fields: [String: KeyPath<PhysicsV1, Double>] = [
    "suspension_left": \.suspensionL, "suspension_right": \.suspensionR,
    "drive_left": \.angleL, "drive_right": \.angleR,
    "caster_swivel": \.swivel, "caster_axle": \.roller,
    "front_bumper_slide": \.bumper, "lds_cap_press": \.cap,
  ]

  private struct Rotor {
    let node: SCNNode
    let axis: V
    let rpm: Double
    var angle: Float = 0

    mutating func spin(_ seconds: Double) -> Bool {
      let next = Float((seconds * rpm * .pi / 30).remainder(dividingBy: 2 * .pi))
      guard next != angle else { return false }
      angle = next
      node.simdOrientation = simd_quatf(angle: angle, axis: axis)
      return true
    }
  }

  private var mainBrush: Rotor?
  private var sideBrushes = [Rotor]()

  init(_ rig: MechanicsRig) {
    self.rig = rig
    func node(_ name: String) -> SCNNode? { root.childNode(withName: name, recursively: true) }
    // All four SDFs define their joint frames at the child origin.
    let axes: [(String, String, V, Bool)] = [
      ("suspension_left", "hub_left", up, true), ("suspension_right", "hub_right", up, true),
      ("drive_left", "wheel_left", axle, false), ("drive_right", "wheel_right", axle, false),
      ("caster_swivel", "caster_fork", up, false), ("caster_axle", "caster_wheel", axle, false),
      ("front_bumper_slide", "front_bumper", V(1,0,0), true), ("lds_cap_press", "lds_cap", up, true)
    ]
    for (name, child, axis, slide) in axes {
      guard let link = node(child) else { continue }
      joints.append(Joint(node: link, field: Self.fields[name]!, axis: axis, slide: slide,
                          parentToJoint: link.simdTransform, jointToChild: matrix_identity_float4x4))
    }
    mainBrush = Rotor(node: node("main_brush")!, axis: axle, rpm: rig.mainRPM)
    for hub in node("chassis")!.childNodes where hub.name == "side_brush" {
      sideBrushes.append(Rotor(node: hub, axis: hub.simdPosition.y > 0 ? -up : up, rpm: rig.sideRPM))
    }
  }

  /// Cumulative motor-on times. Always update both before deciding to draw.
  @discardableResult func setBrushes(_ elapsed: (main: Double, side: Double)) -> Bool {
    var moved = mainBrush?.spin(elapsed.main) ?? false
    for i in sideBrushes.indices where sideBrushes[i].spin(elapsed.side) { moved = true }
    return moved
  }

  /// Tiny numerical motion of a resting solver must not keep the scene
  /// drawing. Compare against the last *drawn* pose, so slow motion adds up.
  @discardableResult func apply(_ state: PhysicsV1, running: Bool) -> Bool {
    // A latest-only read can precede the UI drain on a model change.
    // The all-zero sample is the neutral pose, without an engine source.
    guard state.model == modelID.rawValue || (state.run == 0 && state.sequence == 0) else { return false }
    let light = running && state.hasHead && state.spinning && scanner != nil
    if let last, last.run == state.run, last.epoch == state.epoch,
      glowing == light, last.hasHead == state.hasHead, last.hasCap == state.hasCap,
      last.hasRoller == state.hasRoller,
      abs(state.roll - last.roll) < 1e-5, abs(state.pitch - last.pitch) < 1e-5,
      !state.hasHead || abs(state.head - last.head) < 1e-5,
      joints.allSatisfy({ j in abs(state[keyPath: j.field] - last[keyPath: j.field]) < (j.slide ? 1e-6 : 1e-5) })
    { return false }
    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    defer { SCNTransaction.commit() }
    last = state
    root.simdOrientation = simd_quatf(angle: Float(state.pitch), axis: axle)
      * simd_quatf(angle: Float(state.roll), axis: V(1, 0, 0))
    for j in joints {
      let missing = (j.field == \.cap && !state.hasCap) || (j.field == \.roller && !state.hasRoller)
      j.apply(missing ? 0 : state[keyPath: j.field])
    }
    scanner?.simdOrientation = simd_quatf(angle: state.hasHead ? Float(state.head) : 0, axis: up)
    rig.illuminate(light)
    return true
  }

}
