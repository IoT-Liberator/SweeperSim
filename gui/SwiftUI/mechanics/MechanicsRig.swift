// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// A robot as a SceneKit subtree in SDF metres (+X forward, +Y left, +Z up).
/// The engine poses its joints.
@MainActor final class MechanicsRig {
  private typealias V = SIMD3<Float>
  let profile: UInt32
  let root = SCNNode()
  /// Metres: the shell's radius, and half the height of the robot.
  let radius, centre: Float
  var mainRPM: Double { presentation.mainRPM }
  var sideRPM: Double { presentation.sideRPM }
  let bones: [String: SCNNode]
  /// The number of side brushes drawn.
  var sideBrushes: Int { ["SideA", "SideB"].filter { bones[$0] != nil }.count }
  /// Where a camera looks at the robot from above or below: towards a lone brush.
  let aside: Float
  /// The dark appearance's studio, where the mesh asks for another than usual.
  let backdrop: [[Float]]?
  /// The rating plate's centre, metres, for a robot that has one.
  let plate: SIMD3<Float>?
  var hasScanner: Bool { bones["Scanner"] != nil }
  private let body: RobotNodes
  /// Poses the bones. The scene's copy of the rig does it from the render thread.
  let presentation: RigPresentation

  init(mesh: RobotMesh, dark: Bool, library: URL, artwork: NSImage? = nil) throws {
    // Resolve dynamic colours once, for SceneKit's materials.
    var accent = NSColor.controlAccentColor
    NSAppearance(named: dark ? .darkAqua : .aqua)?.performAsCurrentDrawingAppearance {
      accent = NSColor.controlAccentColor.usingColorSpace(.sRGB) ?? accent
    }
    let manifest = mesh.robot.manifest
    profile = mesh.profile
    radius = mesh.radius / 1000
    centre = mesh.height / 2000
    backdrop = manifest.backdrop
    plate = manifest.plate.map { V($0.center[0], $0.center[1], $0.center[2]) / 1000 }
    let lone = manifest.pivots["SideB"] == nil ? manifest.pivots["SideA"] : nil
    aside = lone.map { $0[1] < 0 ? -0.009 : 0.009 } ?? 0
    body = RobotNodes(mesh.robot, fittedAtStart: mesh.fittedAtStart, accent: accent, artwork: artwork)
    bones = body.bones
    root.simdScale = V(repeating: 0.001)
    for node in body.bones.values { root.addChildNode(node) }
    guard let presentation = RigPresentation(library: library, profile: mesh.profile,
      rpm: (mesh.rpm[0], mesh.rpm[1]), body: body, pivots: manifest.pivots)
    else { throw RobotMesh.Failure(errorDescription: L.errorModel) }
    self.presentation = presentation
  }

  /// Poses the joints as `sample` has them; without one, neutral. The brushes
  /// stand as far as `time` seconds of running have turned them. False when
  /// nothing visible has changed.
  func display(_ sample: PhysicsV1?, running: Bool, time: (main: Double, side: Double)) -> Bool {
    presentation.draw(sample: sample, running: running, time: time)
  }

  /// As [`RobotNodes.fit`].
  func fit(_ changed: [String: Bool]) -> Bool { body.fit(changed) }
}

/// The rig's function, for before a run and after the session closes. No native
/// session or simulation is created here.
private final class RigFunction {
  typealias Call = @convention(c) (UInt32, UnsafeRawPointer?, UInt32, UnsafePointer<Float>?,
    Double, Double, Double, Double, UnsafeMutablePointer<Float>?, UInt32) -> Int32
  let call: Call

  init?(_ url: URL) {
    guard let handle = AppLibrary.handle(url),
      let address = dlsym(handle, "sweepersim_native_view_rig_v1")
    else { return nil }
    call = unsafeBitCast(address, to: Call.self)
  }
}

/// Place the bones' nodes from the same world-space deltas as the other
/// renderers. One rig's presentation is used by one thread.
final class RigPresentation: @unchecked Sendable {
  /// The order of `view-rig.h`.
  static let names = ["Case", "Bumper", "Cap", "Scanner", "Beam", "Left", "Right", "Fork", "Roller",
    "Main", "SideA", "SideB", "Dock", "Ground", "StationGround", "Indicator", "ArmL", "ArmR"]
  private let function: RigFunction
  private let profile: UInt32
  let mainRPM, sideRPM: Double
  private var pivots = [Float](repeating: 0, count: 18 * 3)
  private var deltas = [simd_float4x4](repeating: matrix_identity_float4x4, count: 18)
  private var shown = [simd_float4x4](repeating: matrix_identity_float4x4, count: 18)
  private let nodes: [(index: Int, node: SCNNode)]
  private var glowing = false
  private let lamps: [(material: SCNMaterial, lit: NSColor, unlit: NSColor)]
  private let beams: [SCNNode]

  @MainActor init?(library: URL, profile: UInt32, rpm: (main: Double, side: Double), body: RobotNodes,
                   pivots millimetres: [String: [Float]]) {
    guard let function = RigFunction(library) else { return nil }
    self.function = function
    self.profile = profile
    (mainRPM, sideRPM) = rpm
    nodes = Self.names.enumerated().compactMap { index, name in body.bones[name].map { (index, $0) } }
    lamps = body.lamps
    beams = ["Beam", "Indicator"].compactMap { body.bones[$0] }
    for (index, name) in Self.names.enumerated() {
      for (i, value) in (millimetres[name] ?? []).prefix(3).enumerated() { pivots[index * 3 + i] = value }
    }
  }

  private func illuminate(_ light: Bool) {
    guard light != glowing else { return }
    glowing = light
    for lamp in lamps { lamp.material.emission.contents = light ? lamp.lit : lamp.unlit }
    for beam in beams { beam.isHidden = !light }
  }

  /// As [`MechanicsRig.display`].
  func draw(sample: PhysicsV1?, running: Bool, time: (main: Double, side: Double)) -> Bool {
    var frame = sample ?? PhysicsV1()
    if sample == nil {
      frame.abi = 1
      frame.model = profile
    }
    let status = deltas.withUnsafeMutableBytes { memory in
      function.call(profile, &frame, running ? 1 : 0, pivots,
        mainRPM, sideRPM, time.main, time.side, memory.bindMemory(to: Float.self).baseAddress,
        UInt32(Self.names.count))
    }
    guard status >= 0 else { return false }
    let light = status == 1
    // Keep resting solver noise from continuously waking the renderer.
    guard glowing != light || nodes.contains(where: {
      let a = deltas[$0.index], b = shown[$0.index]
      for column in 0..<4 {
        let d = a[column] - b[column]
        if simd_length_squared(d) >= (column == 3 ? 1e-6 : 1e-10) { return true }
      }
      return false
    }) else { return false }

    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    defer { SCNTransaction.commit() }
    for (index, node) in nodes {
      shown[index] = deltas[index]
      node.simdTransform = deltas[index]
    }
    illuminate(light)
    return true
  }
}
