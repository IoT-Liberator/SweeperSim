// SPDX-License-Identifier: Apache-2.0
// Build with tools/build/export-mechanics.sh. This process creates no windows.
import AppKit
import SceneKit
import simd

private typealias V = SIMD3<Float>
private typealias M = simd_float4x4
private let x = V(1,0,0), y = V(0,1,0), z = V(0,0,1)

private struct Failure: Error, CustomStringConvertible {
  var description: String
  init(_ value: String) { description = value }
}

private struct Material: Encodable, Hashable {
  let color: [Float], emission: [Float], metalness: Float, roughness: Float
  let texture: String?
  let specular: Float
  let reflection, softbox: Float?
  let lamp: [Float]?

  // The format requires an explicit null for an untextured surface.
  enum Keys: CodingKey { case color, emission, metalness, roughness, texture, specular, reflection, softbox, lamp }
  func encode(to encoder: Encoder) throws {
    var c = encoder.container(keyedBy: Keys.self)
    try c.encode(color, forKey: .color)
    try c.encode(emission, forKey: .emission)
    try c.encode(metalness, forKey: .metalness)
    try c.encode(roughness, forKey: .roughness)
    try c.encode(texture, forKey: .texture)
    try c.encode(specular, forKey: .specular)
    try c.encodeIfPresent(reflection, forKey: .reflection)
    try c.encodeIfPresent(softbox, forKey: .softbox)
    try c.encodeIfPresent(lamp, forKey: .lamp)
  }
}

private struct Part: Encodable {
  let bone: String
  let material, firstIndex, indexCount: Int
  let bristles, plate: Bool?
}

private struct Manifest: Encodable {
  let version = 1
  let id: UInt32
  let vertexCount, indexCount: Int
  let parts: [Part], materials: [Material], pivots: [String: [Float]]
  let plate: Plate?
  let backdrop: [[Float]]?
}

private struct Plate: Encodable {
  let center, size: [Float]
}

private struct Vertex {
  var position, normal: V
  var uv: SIMD2<Float>
}

// SceneKit may interleave its position, normal and texture streams.
private struct Source {
  let bytes: Data
  let offset, stride: Int
  init(_ source: SCNGeometrySource?, _ dimension: Int, _ count: Int) throws {
    guard let s = source, s.usesFloatComponents, s.bytesPerComponent == 4,
      s.componentsPerVector == dimension, s.vectorCount == count, count > 0,
      s.dataOffset + (count - 1) * s.dataStride + 4 * dimension <= s.data.count
    else { throw Failure("Unexpected SceneKit vertex format") }
    bytes = s.data
    offset = s.dataOffset
    stride = s.dataStride
  }
  subscript(_ v: Int, _ c: Int) -> Float {
    bytes.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: offset + v * stride + 4 * c, as: Float.self) }
  }
  func xyz(_ v: Int) -> V { V(self[v,0], self[v,1], self[v,2]) }
}

private func rgb(_ color: NSColor) throws -> [Float] {
  guard let c = color.usingColorSpace(.sRGB) else { throw Failure("Expected an RGB material") }
  return [c.redComponent, c.greenComponent, c.blueComponent, c.alphaComponent].map { Float(min(1, max(0, $0))) }
}

@MainActor private func draw(_ image: NSImage) throws -> Data {
  let w = Int(image.size.width), h = Int(image.size.height)
  guard let ctx = CGContext(data: nil, width: w, height: h, bitsPerComponent: 8, bytesPerRow: 4 * w,
    space: CGColorSpace(name: CGColorSpace.sRGB)!, bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue)
  else { throw Failure("Cannot create sRGB canvas") }
  NSGraphicsContext.saveGraphicsState()
  defer { NSGraphicsContext.restoreGraphicsState() }
  NSGraphicsContext.current = NSGraphicsContext(cgContext: ctx, flipped: false)
  image.draw(in: CGRect(x: 0, y: 0, width: w, height: h), from: .zero, operation: .copy, fraction: 1)
  guard let bitmap = ctx.makeImage(),
    let png = NSBitmapImageRep(cgImage: bitmap).representation(using: .png, properties: [:])
  else { throw Failure("Cannot encode a diffuse texture") }
  // AppKit can add an EXIF block. Retain pixel data and the sRGB intent only.
  var clean = Data(png.prefix(8))
  var offset = 8
  while offset + 12 <= png.count {
    let count = png.withUnsafeBytes { Int($0.loadUnaligned(fromByteOffset: offset, as: UInt32.self).bigEndian) }
    let next = offset + 12 + count
    guard next <= png.count else { throw Failure("Truncated PNG chunk") }
    let kind = String(decoding: png[offset+4..<offset+8], as: UTF8.self)
    switch kind {
    case "IHDR", "sRGB", "IDAT", "IEND": clean.append(png[offset..<next])
    default:
      if png[offset+4] & 32 == 0 { throw Failure("Unsupported critical PNG chunk") }
    }
    if kind == "IEND" { return clean }
    offset = next
  }
  throw Failure("Incomplete PNG")
}

private struct Group: Hashable {
  let bone: String
  let material: Int
  let bristles, plate: Bool
}

@MainActor private final class Export {
  let rig: DrawnRig
  /// Held so that its parts keep their place under it.
  private let station: SCNNode
  /// The emission of the materials that the scanner's lamp changes.
  private var lit = [ObjectIdentifier: [Float]]()
  private var onPlate = false
  var vertices: [Vertex] = []
  var materials: [Material] = []
  var textures: [Data] = []
  var buckets: [Group: [UInt32]] = [:]
  var pivots = [String: V]()
  var ranges = [(node: SCNNode, bone: String, start: Int, source: Source, count: Int)]()
  var texts = 0, shapes = 0, removed = 0
  /// The robot's vertices come first, the station's from here on.
  var stationStart = 0

  init(_ input: URL, model: MechanicsModel) throws {
    rig = try DrawnRig(url: input, dark: false)
    guard rig.modelID == model else { throw Failure("Unexpected robot ID") }
    station = rig.station()
    // Commit lazy SCNShape/SCNText tessellation and primitive dimensions.
    SCNTransaction.flush()
    // Read what the lamp changes, then put it out again.
    var surfaces = [SCNMaterial]()
    rig.root.enumerateHierarchy { node, _ in surfaces += node.geometry?.materials ?? [] }
    let unlit = try surfaces.map { try rgb($0.emission.contents as? NSColor ?? .black) }
    rig.illuminate(true)
    for (m, off) in zip(surfaces, unlit) {
      let on = try rgb(m.emission.contents as? NSColor ?? .black)
      if on != off { lit[ObjectIdentifier(m)] = Array(on.prefix(3)) }
    }
    rig.illuminate(false)
    pivots["Case"] = .zero
    pivots["Dock"] = .zero
    try visit(rig.root, parent: "Case")
    stationStart = vertices.count
    try visit(station, parent: "Dock")
    guard texts > 0 || model == .mjstg1 else { throw Failure("No text exported") }
  }

  private func visit(_ node: SCNNode, parent: String) throws {
    var bone = parent
    let outerPlate = onPlate
    defer { onPlate = outerPlate }
    if node.name == "label_plate" { onPlate = true }
    switch node.name {
    case "front_bumper": bone = "Bumper"
    case "lds_cap": bone = "Cap"
    case "turret": bone = "Scanner"
    case "wheel_left": bone = "Left"
    case "wheel_right": bone = "Right"
    case "hub_left": bone = "ArmL"
    case "hub_right": bone = "ArmR"
    case "caster_fork": bone = "Fork"
    case "caster_wheel": bone = "Roller"
    case "main_brush": bone = "Main"
    case "side_brush": bone = pivots["SideA"] == nil ? "SideA" : "SideB"
    case "s50_rating_label": throw Failure("Non-generic rating plate")
    default: break
    }
    if node.isHidden {
      // The short light stripe is the only normally hidden child of the turret.
      guard node.parent === rig.scanner, node.geometry is SCNBox else {
        throw Failure("Unrecognized hidden geometry")
      }
      bone = "Beam"
    }
    if bone != parent {
      guard pivots[bone] == nil else { throw Failure("Duplicate bone " + bone) }
      pivots[bone] = bone == "Beam" ? pivots["Scanner"] : node.simdWorldPosition * 1000
    }
    if let g = node.geometry { try add(node, g, bone) }
    for child in node.childNodes { try visit(child, parent: bone) }
  }

  private func material(_ m: SCNMaterial) throws -> Int {
    var texture: String?
    var color: [Float]
    if let image = m.diffuse.contents as? NSImage {
      let png = try draw(image)
      if !textures.contains(png) { textures.append(png) }
      texture = "diffuse-\(textures.firstIndex(of: png)!).png"
      color = [1,1,1,1]
    } else if let solid = m.diffuse.contents as? NSColor {
      color = try rgb(solid)
    } else { throw Failure("Unrecognized diffuse surface") }
    color[3] *= Float(m.transparency)
    let glow = try rgb(m.emission.contents as? NSColor ?? .black)
    // The source is Blinn. A reflective studio map is a lighting effect.
    let roughness = Float(1 - min(1, max(0, m.shininess)))
    let specular = try rgb(m.specular.contents as? NSColor ?? .black)[0]
    let reflection = m.reflective.contents is NSImage ? Float(m.reflective.intensity) : nil
    let entry = Material(color: color, emission: Array(glow.prefix(3)), metalness: 0,
                         roughness: roughness, texture: texture, specular: specular, reflection: reflection,
                         softbox: m.shaderModifiers?[.surface] == nil ? nil : m.value(forKey: StudioFinish.softboxKey) as? Float, lamp: lit[ObjectIdentifier(m)])
    if let i = materials.firstIndex(of: entry) { return i }
    materials.append(entry)
    return materials.count - 1
  }

  private func add(_ node: SCNNode, _ g: SCNGeometry, _ bone: String) throws {
    let count = g.sources(for: .vertex).first?.vectorCount ?? 0
    let pos = try Source(g.sources(for: .vertex).first, 3, count)
    let nrm = try Source(g.sources(for: .normal).first, 3, count)
    let tex = try g.sources(for: .texcoord).first.map { try Source($0, 2, count) }
    let base = vertices.count
    let t = node.simdWorldTransform // includes the SCNNode pivot of each glyph
    let normalMatrix = simd_float3x3([t.columns.0.xyz, t.columns.1.xyz, t.columns.2.xyz]).inverse.transpose
    for i in 0..<count {
      let p = (t * SIMD4(pos.xyz(i), 1)).xyz * 1000
      let n = normalMatrix * nrm.xyz(i)
      guard simd_length_squared(n) > 0 else { throw Failure("Zero normal on \(bone) \(type(of:g))") }
      let uv = tex.map { SIMD2($0[i,0], $0[i,1]) } ?? .zero
      vertices.append(Vertex(position: p, normal: simd_normalize(n), uv: uv))
    }
    var kept = 0
    guard !g.materials.isEmpty else { throw Failure("Missing material") }
    for (number, element) in g.elements.enumerated() {
      let width = element.bytesPerIndex
      guard element.primitiveType == .triangles, width == 2 || width == 4,
        element.data.count == width * 3 * element.primitiveCount else {
        throw Failure("Unexpected SceneKit index format")
      }
      guard element.primitiveCount > 0 else { continue }
      let index = try material(g.materials[number % g.materials.count])
      guard tex != nil || materials[index].texture == nil else { throw Failure("Missing texture coordinates") }
      let bristles = g.shaderModifiers?[.geometry] != nil
      let group = Group(bone: bone, material: index, bristles: bristles, plate: onPlate)
      var block = [UInt32]()
      block.reserveCapacity(element.primitiveCount * 3)
      try element.data.withUnsafeBytes { (bytes: UnsafeRawBufferPointer) in
        func at(_ i: Int) throws -> Int {
          let raw = width == 2 ? UInt32(bytes.loadUnaligned(fromByteOffset: i*2, as: UInt16.self))
                               : bytes.loadUnaligned(fromByteOffset: i*4, as: UInt32.self)
          guard raw < count else { throw Failure("Index outside vertex stream") }
          return base + Int(raw)
        }
        for i in stride(from: 0, to: element.primitiveCount * 3, by: 3) {
          let a = try at(i), b = try at(i+1), c = try at(i+2)
          let p = vertices[a], q = vertices[b], r = vertices[c]
          let u = SIMD3<Double>(q.position) - SIMD3<Double>(p.position)
          let v = SIMD3<Double>(r.position) - SIMD3<Double>(p.position)
          let face = simd_cross(u, v)
          if simd_length_squared(face) < 1e-16 { removed += 1; continue }
          let normals = SIMD3<Double>(p.normal) + SIMD3<Double>(q.normal) + SIMD3<Double>(r.normal)
          let flip = simd_dot(face, normals) < 0
          block.append(UInt32(a))
          block.append(UInt32(flip ? c : b))
          block.append(UInt32(flip ? b : c))
        }
      }
      kept += block.count
      buckets[group, default: []].append(contentsOf: block)
    }
    guard kept > 0 else { throw Failure("Empty \(type(of:g)) on \(bone)") }
    if g is SCNText { texts += 1 }
    if g is SCNShape { shapes += 1 }
    ranges.append((node, bone, base, pos, count))
  }
}

private extension SIMD4 where Scalar == Float {
  var xyz: V { V(x,y,z) }
}

private extension Export {
  // Check exported neutral coordinates and pivots against the original hierarchy
  // under a simultaneous articulation of every joint. The dock stays fixed.
  func checkPose() throws -> Float {
    var frame = PhysicsV1()
    frame.run = 1
    frame.model = rig.modelID.rawValue
    frame.flags = rig.scanner == nil ? 32 : 51
    frame.roll = 0.1
    frame.pitch = -0.12
    frame.suspensionL = 0.004
    frame.suspensionR = -0.003
    frame.angleL = 1.1
    frame.angleR = -0.7
    frame.swivel = -0.35
    frame.roller = 0.9
    frame.bumper = -0.005
    frame.cap = -0.001
    frame.head = 0.4
    let time = (main: 0.013, side: 0.065)
    let oracle = DrawnReference(rig)
    guard oracle.apply(frame, running: true), oracle.setBrushes(time) else {
      throw Failure("Pose not accepted")
    }
    SCNTransaction.flush()
    let body = simd_quatf(angle: Float(frame.pitch), axis: y) * simd_quatf(angle: Float(frame.roll), axis: x)
    func moved(_ position: V, _ bone: String) throws -> V {
      var p = position
      func spin(_ axis: V, _ angle: Double, around name: String) throws {
        guard let c = pivots[name] else { throw Failure("Missing pivot " + name) }
        p = c + simd_quatf(angle: Float(angle), axis: axis).act(p - c)
      }
      switch bone {
      case "Dock": return p
      case "Case": break
      case "Bumper": p += x * Float(frame.bumper * 1000)
      case "Cap": p += z * Float(frame.cap * 1000)
      case "Scanner", "Beam": try spin(z, frame.head, around: "Scanner")
      case "Left", "ArmL":
        if bone == "Left" { try spin(y, frame.angleL, around: bone) }
        p += z * Float(frame.suspensionL * 1000)
      case "Right", "ArmR":
        if bone == "Right" { try spin(y, frame.angleR, around: bone) }
        p += z * Float(frame.suspensionR * 1000)
      case "Roller", "Fork":
        if bone == "Roller" { try spin(y, frame.roller, around: bone) }
        try spin(z, frame.swivel, around: "Fork")
      case "Main": try spin(y, time.main * rig.mainRPM * .pi / 30, around: bone)
      case "SideA", "SideB":
        let speed = pivots[bone]!.y > 0 ? -rig.sideRPM : rig.sideRPM
        try spin(z, time.side * speed * .pi / 30, around: bone)
      default: throw Failure("Unexpected bone " + bone)
      }
      return body.act(p)
    }
    var worst: Float = 0
    for range in ranges {
      let world = range.node.simdWorldTransform
      for i in 0..<range.count {
        let expected = (world * SIMD4(range.source.xyz(i), 1)).xyz * 1000
        let actual = try moved(vertices[range.start + i].position, range.bone)
        let d = simd_distance(expected, actual)
        guard d < 0.003 else { throw Failure("Pose deviation \(d) mm on \(range.bone)") }
        worst = max(worst, d)
      }
    }
    return worst
  }

  /// Write `NAME/robot` and `NAME/dock` under `output`, one mesh each.
  func write(_ output: URL) throws {
    let deviation = try checkPose()
    let folder = output.appendingPathComponent(rig.modelID.file)
    var totals = (parts: 0, indices: 0)
    for (name, own, station) in [("robot", 0..<stationStart, false),
                                 ("dock", stationStart..<vertices.count, true)] {
      let written = try write(folder.appendingPathComponent(name), vertices: own, station: station)
      totals.parts += written.parts
      totals.indices += written.indices
    }
    print("\(rig.modelID.rawValue) \(rig.modelID.file) vertices=\(vertices.count) triangles=\(totals.indices / 3) parts=\(totals.parts) materials=\(materials.count) textures=\(textures.count) text=\(texts) shapes=\(shapes) degenerate=\(removed) poseMaxMm=\(deviation)")
  }

  /// One half of the scene, with its own vertex, material and texture numbering.
  private func write(_ folder: URL, vertices own: Range<Int>, station: Bool) throws
    -> (parts: Int, indices: Int) {
    let groups = buckets.keys.filter { ($0.bone == "Dock") == station && !buckets[$0]!.isEmpty }.sorted {
      if $0.bone != $1.bone { return $0.bone < $1.bone }
      if $0.material != $1.material { return $0.material < $1.material }
      return ($0.plate ? 1 : 0, $0.bristles ? 1 : 0) < ($1.plate ? 1 : 0, $1.bristles ? 1 : 0)
    }
    guard !groups.isEmpty else { return (0, 0) }
    try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
    let used = Set(groups.map(\.material)).sorted()
    let images = Set(used.compactMap { materials[$0].texture }).compactMap {
      Int($0.dropFirst("diffuse-".count).dropLast(".png".count))
    }.sorted()
    let local = used.map { index -> Material in
      let m = materials[index]
      let texture = m.texture.map { name in
        "diffuse-\(images.firstIndex { name == "diffuse-\($0).png" }!).png"
      }
      return Material(color: m.color, emission: m.emission, metalness: m.metalness,
                      roughness: m.roughness, texture: texture, specular: m.specular,
                      reflection: m.reflection, softbox: m.softbox, lamp: m.lamp)
    }
    var words = [UInt32]()
    words.reserveCapacity(own.count * 8 + groups.reduce(0) { $0 + buckets[$1]!.count })
    for v in vertices[own] {
      for f in [v.position.x, v.position.y, v.position.z, v.normal.x, v.normal.y, v.normal.z, v.uv.x, v.uv.y] {
        guard f.isFinite else { throw Failure("Invalid vertex") }
        words.append(f.bitPattern.littleEndian)
      }
    }
    let base = words.count
    var parts = [Part]()
    for group in groups {
      let indices = buckets[group]!
      guard indices.allSatisfy({ own.contains(Int($0)) }) else {
        throw Failure("Robot and station share a vertex")
      }
      parts.append(Part(bone: group.bone, material: used.firstIndex(of: group.material)!,
                        firstIndex: words.count - base, indexCount: indices.count,
                        bristles: group.bristles ? true : nil, plate: group.plate ? true : nil))
      words.append(contentsOf: indices.map { ($0 - UInt32(own.lowerBound)).littleEndian })
    }
    let scene = Manifest(id: rig.modelID.rawValue, vertexCount: own.count, indexCount: words.count - base,
                         parts: parts, materials: local,
                         pivots: pivots.filter { ($0.key == "Dock") == station }.mapValues { [$0.x,$0.y,$0.z] },
                         plate: !station && rig.modelID == .s50 ? Plate(center: [-84.5, 0, 14.5], size: [99, 29]) : nil,
                         // A lighter studio keeps the black fingers of the S6's station in view.
                         backdrop: !station && rig.modelID == .s6Pure
                           ? [0x9ca9b9, 0x637387, 0x2b394e].map { rgb in [16, 8, 0].map { Float(rgb >> $0 & 255) / 255 } } : nil)
    let encoder = JSONEncoder()
    encoder.outputFormatting = [.prettyPrinted, .sortedKeys, .withoutEscapingSlashes]
    for (i, image) in images.enumerated() {
      try textures[image].write(to: folder.appendingPathComponent("diffuse-\(i).png"), options: .atomic)
    }
    try words.withUnsafeBytes { try Data($0).write(to: folder.appendingPathComponent("mesh.bin"), options: .atomic) }
    try encoder.encode(scene).write(to: folder.appendingPathComponent("scene.json"), options: .atomic)
    return (parts.count, scene.indexCount)
  }
}

@main @MainActor private enum ExportTool {
  static func main() {
    do {
      guard CommandLine.arguments.count == 3,
        let path = ProcessInfo.processInfo.environment["SWEEPERSIM_LABEL_SVG"],
        !FileManager.default.fileExists(atPath: path),
        RatingPlate.artwork == nil
      else { throw Failure("Use tools/build/export-mechanics.sh for public models only") }
      NSApplication.shared.setActivationPolicy(.prohibited)
      let input = URL(fileURLWithPath: CommandLine.arguments[1])
      let output = URL(fileURLWithPath: CommandLine.arguments[2])
      for model in MechanicsModel.allCases {
        try autoreleasepool {
          let scene = try Export(input.appendingPathComponent(model.file + "/robot.sdf"), model: model)
          try scene.write(output)
        }
      }
    } catch {
      FileHandle.standardError.write(Data("Export failed: \(error)\n".utf8))
      exit(1)
    }
  }
}
