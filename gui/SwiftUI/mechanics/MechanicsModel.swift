// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// One line of `robots/registry.tsv`, completed from the robot's description.
struct RobotRecord {
  let id: UInt32
  /// The directory under `robots/`.
  let directory: String
  let title: String
  /// The SDF model name.
  let name: String
  let sideBrushes: Int

  /// The app carries a copy of the list in `Resources/robots`; the build
  /// tools and the checks run from the project root.
  static let all: [RobotRecord] = {
    var robots = URL(fileURLWithPath: "robots", isDirectory: true)
    if let bundled = Bundle.main.resourceURL?.appendingPathComponent("robots", isDirectory: true),
      FileManager.default.fileExists(atPath: bundled.appendingPathComponent("registry.tsv").path) {
      robots = bundled
    }
    guard let list = try? String(contentsOf: robots.appendingPathComponent("registry.tsv"), encoding: .utf8)
    else { fatalError("Missing robots/registry.tsv") }
    return list.split(whereSeparator: \.isNewline).filter { !$0.hasPrefix("#") }.map { line in
      let fields = line.split(separator: "\t").map(String.init)
      guard fields.count == 5, let id = UInt32(fields[0]),
        let sdf = try? Data(contentsOf: robots.appendingPathComponent(fields[1] + "/robot.sdf")),
        let facts = RobotRecord.facts(sdf)
      else { fatalError("Bad robot list entry: \(line)") }
      return RobotRecord(id: id, directory: fields[1], title: fields[4], name: facts.name,
        sideBrushes: facts.sideBrushes)
    }
  }()

  /// The model name and one side brush or two; nil for a file without a named model.
  static func facts(_ sdf: Data) -> (name: String, sideBrushes: Int)? {
    guard let model = (try? XMLDocument(data: sdf, options: .nodeLoadExternalEntitiesNever))?
      .rootElement()?.elements(forName: "model").first,
      let name = model.attribute(forName: "name")?.stringValue
    else { return nil }
    let twin = model.elements(forName: "sim:cleaning_mechanisms").first?.elements(forName: "sim:side_brushes").first
    return (name, twin == nil ? 1 : 2)
  }
}

/// The robots this app has a drawing for, by their ID in the registry. A
/// preview never selects a different robot for the engine, whose model is
/// fixed for the life of the process.
enum MechanicsModel: UInt32, CaseIterable {
  case s50 = 1, s6Pure, mjstg1 = 4

  var record: RobotRecord {
    guard let record = RobotRecord.all.first(where: { $0.id == rawValue })
    else { fatalError("Robot \(rawValue) is not in robots/registry.tsv") }
    return record
  }

  /// The robot's directory under `robots/`.
  var file: String { record.directory }
}

private typealias V = SIMD3<Float>
private let up = V(0, 0, 1)
private let axle = V(0, 1, 0)

private func transform(_ offset: V, _ turn: simd_quatf = simd_quatf(angle: 0, axis: up)) -> simd_float4x4 {
  var t = simd_float4x4(turn)
  t.columns.3 = SIMD4(offset, 1)
  return t
}

/// The SDF subset used by the bundled robots. Link poses are in model
/// space, collision and sensor poses in their link, joint poses in the
/// child. All models give joint axes in the joint frame.
private extension XMLElement {
  func part(_ tag: String) throws -> XMLElement {
    guard let child = elements(forName: tag).first else { throw CocoaError(.fileReadCorruptFile) }
    return child
  }

  func field(_ key: String) throws -> String {
    guard let text = attribute(forName: key)?.stringValue else { throw CocoaError(.fileReadCorruptFile) }
    return text
  }

  func numbers(_ n: Int) throws -> [Float] {
    let words = (stringValue ?? "").split(whereSeparator: \.isWhitespace)
    let values = words.compactMap { Float($0) }
    guard words.count == n, values.count == n, values.allSatisfy(\.isFinite) else {
      throw CocoaError(.fileReadCorruptFile)
    }
    return values
  }

  func scalar(_ tag: String) throws -> Float { try part(tag).numbers(1)[0] }
  func vector(_ tag: String) throws -> V { try V(part(tag).numbers(3)) }

  func pose() throws -> simd_float4x4 {
    guard let pose = elements(forName: "pose").first else { return matrix_identity_float4x4 }
    let p = try pose.numbers(6)
    let q = simd_quatf(angle: p[5], axis: up) * simd_quatf(angle: p[4], axis: axle)
      * simd_quatf(angle: p[3], axis: V(1, 0, 0))
    return transform(V(p[0], p[1], p[2]), q)
  }
}

/// One SceneKit subtree, in SDF metres (+X forward, +Y left, +Z up).
/// The same nodes and transforms are exercised by the image-free checks.
@MainActor final class MechanicsRig {
  let modelID: MechanicsModel
  let root = SCNNode()
  private(set) var radius: Float = 0
  private(set) var centre: Float = 0
  private(set) var scanner: SCNNode?
  private(set) var glowing = false
  private var s50: S50Housing?
  private(set) var mainRPM = 0.0, sideRPM = 0.0
  private var emitter: SCNMaterial?
  private var beam: SCNNode?
  private let accent: NSColor

  private var presentation: RigPresentation?
  var usesSharedPose: Bool { presentation != nil }

  init(url: URL, dark: Bool, library: URL? = nil) throws {
    // Resolve dynamic colours once, for SceneKit's materials.
    let appearance = NSAppearance(named: dark ? .darkAqua : .aqua)
    func color(_ source: NSColor) -> NSColor {
      var result = source
      appearance?.performAsCurrentDrawingAppearance { result = source.usingColorSpace(.sRGB) ?? source }
      return result
    }
    accent = color(.controlAccentColor)

    let document = try XMLDocument(contentsOf: url, options: .nodeLoadExternalEntitiesNever)
    guard let model = try document.rootElement()?.part("model") else { throw CocoaError(.fileReadCorruptFile) }
    let name = try model.field("name")
    guard let record = RobotRecord.all.first(where: { $0.name == name }),
      let drawing = MechanicsModel(rawValue: record.id) else { throw CocoaError(.fileReadCorruptFile) }
    modelID = drawing
    let links = model.elements(forName: "link")
    var nodes = [String: SCNNode]()
    var poses = [String: simd_float4x4]()
    for link in links {
      let name = try link.field("name")
      let node = SCNNode()
      node.name = name
      nodes[name] = node
      poses[name] = try link.pose()
    }
    guard let chassis = nodes["chassis"], let origin = poses["chassis"] else {
      throw CocoaError(.fileReadCorruptFile)
    }
    root.addChildNode(chassis)
    chassis.simdTransform = origin
    var coverage: Float = 0
    for joint in model.elements(forName: "joint") {
      let name = try joint.field("name")
      guard let parent = try joint.part("parent").stringValue, let child = try joint.part("child").stringValue,
            let a = nodes[parent], let b = nodes[child], let p = poses[parent], let q = poses[child]
      else { throw CocoaError(.fileReadCorruptFile) }
      a.addChildNode(b)
      b.simdTransform = p.inverse * q
      if name == "front_bumper_slide" { coverage = try joint.scalar("sim:angular_coverage_rad") }
    }

    // Keep collision frames for the articulated shell, cap and scanner.
    // The visible meshes use the same poses but do not change simulation.
    var front, rear, cap: SCNNode?
    var headRadius: Float = 0, capRadius: Float = 0, capThickness: Float = 0
    var tyreScale = V(repeating: 1), casterScale = V(repeating: 1)
    for link in links {
      guard let node = try nodes[link.field("name")] else { throw CocoaError(.fileReadCorruptFile) }
      for shape in link.elements(forName: "collision") {
        let cylinder = try shape.part("geometry").part("cylinder")
        let r = try cylinder.scalar("radius"), h = try cylinder.scalar("length")
        let part = SCNNode()
        part.name = try shape.field("name")
        part.simdTransform = try shape.pose()
        node.addChildNode(part)
        switch part.name {
        case "body": centre = part.simdPosition.z
        case "shell":
          // Only the front arc travels with the bumper.
          let fixed = SCNNode()
          fixed.name = "fixed_shell"
          fixed.simdTransform = chassis.simdWorldTransform.inverse * part.simdWorldTransform
          chassis.addChildNode(fixed)
          front = part
          rear = fixed
          radius = r
        case "tyre": tyreScale = V(r / 0.035, h / 0.022, r / 0.035)
        case "roller": casterScale = V(r / 0.0125, h / 0.010, r / 0.0125)
        case "cap":
          cap = part
          capRadius = r
          capThickness = h
        case "turret":
          scanner = part
          headRadius = r
          let ray = stripe(part, V(2.4 * r, 0.045 * r, 0.045 * r), V(2.2 * r, 0, 0), accent)
          ray.geometry?.firstMaterial?.emission.contents = accent
          ray.isHidden = true
          beam = ray
        default: throw CocoaError(.fileReadCorruptFile)
        }
      }
    }
    guard let front, let rear else { throw CocoaError(.fileReadCorruptFile) }
    let tools = try model.part("sim:cleaning_mechanisms")
    let roller = try tools.part("sim:main_brush")
    let twin = tools.elements(forName: "sim:side_brushes").first
    let side = try twin ?? tools.part("sim:side_brush")
    let positions = twin == nil ? ["sim:position"] : ["sim:left_position", "sim:right_position"]
    let kit = try MechanicsKit(nodes: nodes, chassis: chassis, front: front, rear: rear, cap: cap,
      turret: scanner, radius: radius, half: coverage / 2, centre: front.simdPosition.z,
      headRadius: headRadius, capRadius: capRadius, capThickness: capThickness,
      tyreScale: tyreScale, casterScale: casterScale, roller: roller.vector("sim:position") * 1000,
      width: roller.scalar("sim:width") * 1000, diameter: roller.scalar("sim:diameter") * 1000,
      sides: positions.map { try side.vector($0) * 1000 }, sweep: side.scalar("sim:sweep_radius") * 1000)
    let hubs: [SCNNode]
    switch modelID {
    case .s50:
      let housing = S50Housing()
      s50 = housing
      housing.shell(front: front, rear: rear, radius: radius, half: kit.half, centre: kit.centre)
      if let cap { housing.cap(on: cap, radius: capRadius, thickness: capThickness) }
      if let scanner {
        housing.cover(on: chassis, head: scanner.simdPosition, radius: headRadius)
        housing.scanner(on: scanner, radius: headRadius)
      }
      hubs = S50Underside.install(kit)
    case .s6Pure: hubs = S6PureModel.install(kit)
    case .mjstg1: hubs = MJSTG1Model.install(kit)
    }
    emitter = scanner?.childNode(withName: "scanner_emitter", recursively: true)?.geometry?.firstMaterial
    let main = kit.mainBrush(for: modelID)
    mainRPM = Double(try roller.scalar("sim:rpm"))
    sideRPM = Double(try side.scalar("sim:rpm_normal"))
    for node in hubs { node.name = "side_brush" }
    if let library {
      guard let driver = RigPresentation(library: library, root: root, links: nodes, scanner: scanner,
                                         main: main, sides: hubs)
      else { throw CocoaError(.executableLoad) }
      presentation = driver
    }
  }

  /// A scene built without a runtime is a static export source only.
  func display(_ sample: PhysicsV1?, running: Bool, time: (main: Double, side: Double)) -> Bool {
    presentation?.draw(self, sample: sample, running: running, time: time) ?? false
  }

  private func material(_ color: NSColor) -> SCNMaterial {
    let m = SCNMaterial()
    m.lightingModel = .blinn
    m.diffuse.contents = color
    m.specular.contents = NSColor(white: 0.24, alpha: 1)
    m.shininess = 0.3
    return m
  }

  @discardableResult private func stripe(_ parent: SCNNode, _ size: V, _ at: V, _ color: NSColor) -> SCNNode {
    let shape = SCNBox(width: CGFloat(size.x), height: CGFloat(size.y), length: CGFloat(size.z), chamferRadius: 0)
    shape.firstMaterial = material(color)
    let node = SCNNode(geometry: shape)
    node.simdPosition = at
    parent.addChildNode(node)
    return node
  }

  func illuminate(_ light: Bool) {
    if light != glowing {
      glowing = light
      s50?.illuminate(light)
      emitter?.emission.contents = light ? NSColor.white : NSColor.black
      beam?.isHidden = !light
    }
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

/// Place SceneKit nodes from the same world-space deltas as the other
/// renderers. Only the translation changes units between the two spaces.
@MainActor private final class RigPresentation {
  // C order in view-rig.h. The camera, stand and lights are separate nodes.
  enum Bone: Int, CaseIterable {
    case body, bumper, cap, scanner, beam, left, right, fork, roller
    case main, sideA, sideB, dock, ground, stationGround, indicator, armL, armR
  }
  private let function: RigFunction
  private let count = Bone.allCases.count
  private var pivots = [Float](repeating: 0, count: 18 * 3)
  private var deltas = [simd_float4x4](repeating: matrix_identity_float4x4, count: 18)
  private var shown = [simd_float4x4](repeating: matrix_identity_float4x4, count: 18)
  private var nodes = [(bone: Bone, node: SCNNode, bind: simd_float4x4)]()

  init?(library: URL, root: SCNNode, links: [String: SCNNode], scanner: SCNNode?,
        main: SCNNode?, sides: [SCNNode]) {
    guard let function = RigFunction(library) else { return nil }
    self.function = function
    func bind(_ bone: Bone, _ node: SCNNode?) {
      guard let node else { return }
      let m = node.simdWorldTransform
      nodes.append((bone, node, m))
      for i in 0..<3 { pivots[bone.rawValue * 3 + i] = m.columns.3[i] * 1000 }
    }
    // Parent nodes first. The station is not a child of this root.
    bind(.body, root)
    bind(.bumper, links["front_bumper"])
    bind(.cap, links["lds_cap"])
    bind(.scanner, scanner)
    bind(.armL, links["hub_left"])
    bind(.armR, links["hub_right"])
    bind(.left, links["wheel_left"])
    bind(.right, links["wheel_right"])
    bind(.fork, links["caster_fork"])
    bind(.roller, links["caster_wheel"])
    bind(.main, main)
    bind(.sideA, sides.first)
    bind(.sideB, sides.dropFirst().first)
  }

  func draw(_ rig: MechanicsRig, sample: PhysicsV1?, running: Bool,
            time: (main: Double, side: Double)) -> Bool {
    var frame = sample ?? PhysicsV1()
    if sample == nil {
      frame.abi = 1
      frame.model = rig.modelID.rawValue
    }
    let status = deltas.withUnsafeMutableBytes { memory in
      function.call(rig.modelID.rawValue, &frame, running ? 1 : 0, pivots,
        rig.mainRPM, rig.sideRPM, time.main, time.side, memory.bindMemory(to: Float.self).baseAddress, UInt32(count))
    }
    guard status >= 0 else { return false }
    let light = status == 1
    // Keep resting solver noise from continuously waking the renderer.
    guard rig.glowing != light || nodes.contains(where: {
      let i = $0.bone.rawValue
      let a = deltas[i], b = shown[i]
      for column in 0..<4 {
        let d = a[column] - b[column]
        if simd_length_squared(d) >= (column == 3 ? 1e-6 : 1e-10) { return true }
      }
      return false
    }) else { return false }

    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    defer { SCNTransaction.commit() }
    for (bone, node, bind) in nodes {
      let i = bone.rawValue
      shown[i] = deltas[i]
      var pose = deltas[i]
      pose.columns.3 *= SIMD4<Float>(0.001, 0.001, 0.001, 1)
      if node === rig.root {
        node.simdTransform = pose
      } else {
        node.simdTransform = node.parent!.simdConvertTransform(pose * bind, from: rig.root.parent)
      }
    }
    rig.illuminate(light)
    return true
  }
}
