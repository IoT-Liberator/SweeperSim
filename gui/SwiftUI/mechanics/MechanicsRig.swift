// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// A robot as a SceneKit subtree in SDF metres (+X forward, +Y left, +Z up),
/// with its station. The engine poses its joints.
@MainActor final class MechanicsRig {
  private typealias V = SIMD3<Float>
  let profile: UInt32
  let root = SCNNode()
  /// Nil for a robot without a station mesh.
  let station: SCNNode?
  /// Metres: the shell's radius, and half the height of the robot.
  let radius, centre: Float
  let mainRPM, sideRPM: Double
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
  private(set) var glowing = false
  private let lamps: [(material: SCNMaterial, lit: NSColor, unlit: NSColor)]
  private let presentation: RigPresentation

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
    mainRPM = mesh.rpm[0]
    sideRPM = mesh.rpm[1]
    backdrop = manifest.backdrop
    plate = manifest.plate.map { V($0.center[0], $0.center[1], $0.center[2]) / 1000 }
    let lone = manifest.pivots["SideB"] == nil ? manifest.pivots["SideA"] : nil
    aside = lone.map { $0[1] < 0 ? -0.009 : 0.009 } ?? 0
    let body = RobotNodes(mesh.robot, accent: accent, artwork: artwork)
    bones = body.bones
    root.simdScale = V(repeating: 0.001)
    for node in body.bones.values { root.addChildNode(node) }
    var lamps = body.lamps
    if let half = mesh.station {
      let nodes = RobotNodes(half, accent: accent, artwork: nil)
      let station = SCNNode()
      station.name = "station"
      station.simdScale = V(repeating: 0.001)
      for node in nodes.bones.values { station.addChildNode(node) }
      self.station = station
      lamps += nodes.lamps
    } else {
      station = nil
    }
    self.lamps = lamps
    guard let presentation = RigPresentation(library: library, bones: body.bones, pivots: manifest.pivots)
    else { throw RobotMesh.Failure(errorDescription: L.errorModel) }
    self.presentation = presentation
  }

  /// Poses the joints as `sample` has them; without one, neutral. The brushes
  /// stand as far as `time` seconds of running have turned them. False when
  /// nothing visible has changed.
  func display(_ sample: PhysicsV1?, running: Bool, time: (main: Double, side: Double)) -> Bool {
    presentation.draw(self, sample: sample, running: running, time: time)
  }

  func illuminate(_ light: Bool) {
    guard light != glowing else { return }
    glowing = light
    for lamp in lamps { lamp.material.emission.contents = light ? lamp.lit : lamp.unlit }
    bones["Beam"]?.isHidden = !light
    bones["Indicator"]?.isHidden = !light
  }
}

/// Holds the library for the lifetime of the scene, including before a run and
/// after the session closes. No native session or simulation is created here.
private final class RigFunction {
  typealias Call = @convention(c) (UInt32, UnsafeRawPointer?, UInt32, UnsafePointer<Float>?,
    Double, Double, Double, Double, UnsafeMutablePointer<Float>?, UInt32) -> Int32
  private let library: UnsafeMutableRawPointer
  let call: Call

  init?(_ url: URL) {
    guard url.isFileURL, let handle = dlopen(url.path, RTLD_LOCAL | RTLD_NOW) else { return nil }
    guard let address = dlsym(handle, "sweepersim_native_view_rig_v1") else {
      dlclose(handle)
      return nil
    }
    library = handle
    call = unsafeBitCast(address, to: Call.self)
  }

  deinit { dlclose(library) }
}

/// Place the bones' nodes from the same world-space deltas as the other
/// renderers.
@MainActor private final class RigPresentation {
  /// The order of `view-rig.h`.
  static let names = ["Case", "Bumper", "Cap", "Scanner", "Beam", "Left", "Right", "Fork", "Roller",
    "Main", "SideA", "SideB", "Dock", "Ground", "StationGround", "Indicator", "ArmL", "ArmR"]
  private let function: RigFunction
  private var pivots = [Float](repeating: 0, count: 18 * 3)
  private var deltas = [simd_float4x4](repeating: matrix_identity_float4x4, count: 18)
  private var shown = [simd_float4x4](repeating: matrix_identity_float4x4, count: 18)
  private let nodes: [(index: Int, node: SCNNode)]

  init?(library: URL, bones: [String: SCNNode], pivots millimetres: [String: [Float]]) {
    guard let function = RigFunction(library) else { return nil }
    self.function = function
    nodes = Self.names.enumerated().compactMap { index, name in bones[name].map { (index, $0) } }
    for (index, name) in Self.names.enumerated() {
      for (i, value) in (millimetres[name] ?? []).prefix(3).enumerated() { pivots[index * 3 + i] = value }
    }
  }

  func draw(_ rig: MechanicsRig, sample: PhysicsV1?, running: Bool,
            time: (main: Double, side: Double)) -> Bool {
    var frame = sample ?? PhysicsV1()
    if sample == nil {
      frame.abi = 1
      frame.model = rig.profile
    }
    let status = deltas.withUnsafeMutableBytes { memory in
      function.call(rig.profile, &frame, running ? 1 : 0, pivots,
        rig.mainRPM, rig.sideRPM, time.main, time.side, memory.bindMemory(to: Float.self).baseAddress,
        UInt32(Self.names.count))
    }
    guard status >= 0 else { return false }
    let light = status == 1
    // Keep resting solver noise from continuously waking the renderer.
    guard rig.glowing != light || nodes.contains(where: {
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
    rig.illuminate(light)
    return true
  }
}
