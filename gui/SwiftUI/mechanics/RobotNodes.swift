// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

private typealias V = SIMD3<Float>

/// SceneKit nodes of one mesh: one node per bone, holding its parts in the
/// neutral pose, in millimetres. A pose moves the bone's node.
@MainActor struct RobotNodes {
  private(set) var bones = [String: SCNNode]()
  /// Materials that change while the scanner's lamp is lit, with both emissions.
  private(set) var lamps = [(material: SCNMaterial, lit: NSColor, unlit: NSColor)]()
  /// The removable parts on as a run starts, and the drawn parts that come and
  /// go with them.
  private var fittedAtStart = Set<String>()
  private var removable = [(part: RobotMesh.Part, node: SCNNode)]()

  init(_ half: RobotMesh.Half, fittedAtStart: Set<String>, accent: NSColor, artwork: NSImage?) {
    self.fittedAtStart = fittedAtStart
    let manifest = half.manifest
    let count = manifest.vertexCount
    let vertices = half.data.subdata(in: 0..<32 * count)
    func source(_ semantic: SCNGeometrySource.Semantic, _ offset: Int, _ components: Int) -> SCNGeometrySource {
      SCNGeometrySource(data: vertices, semantic: semantic, vectorCount: count, usesFloatComponents: true,
        componentsPerVector: components, bytesPerComponent: 4, dataOffset: offset, dataStride: 32)
    }
    let sources = [source(.vertex, 0, 3), source(.normal, 12, 3), source(.texcoord, 24, 2)]
    let images = half.textures.compactMapValues { NSImage(data: $0) }
    var materials = [String: SCNMaterial]()
    for part in manifest.parts {
      if part.plate == true, artwork != nil { continue }
      let described = manifest.materials[part.material]
      let beam = part.bone == "Beam"
      let bristles = part.bristles == true
      let key = "\(part.material) \(beam) \(bristles)"
      let material = materials[key] ?? {
        let made = Self.material(described, image: described.texture.flatMap { images[$0] })
        if beam {
          made.diffuse.contents = accent
          made.emission.contents = accent
        }
        if bristles, let axle = manifest.pivots[part.bone] {
          made.shaderModifiers = (made.shaderModifiers ?? [:]).merging([.geometry: Self.bend(axle)]) { $1 }
        }
        if let lamp = described.lamp, let lit = Self.colour(lamp),
          let unlit = made.emission.contents as? NSColor {
          lamps.append((made, lit, unlit))
        }
        materials[key] = made
        return made
      }()
      let start = 32 * count + 4 * part.firstIndex
      let element = SCNGeometryElement(data: half.data.subdata(in: start..<start + 4 * part.indexCount),
        primitiveType: .triangles, primitiveCount: part.indexCount / 3, bytesPerIndex: 4)
      let geometry = SCNGeometry(sources: sources, elements: [element])
      geometry.firstMaterial = material
      let node = SCNNode(geometry: geometry)
      bone(part.bone).addChildNode(node)
      if part.with != nil || part.without != nil { removable.append((part, node)) }
    }
    bones["Beam"]?.isHidden = true
    bones["Indicator"]?.isHidden = true
    fit([:])
    if let artwork, let plate = manifest.plate { show(artwork, on: plate) }
  }

  /// Shows the parts that are drawn once a hand has put the removable parts
  /// `changed` on (true) or taken them off. False when nothing has changed.
  @discardableResult func fit(_ changed: [String: Bool]) -> Bool {
    let fitted = changed.reduce(into: fittedAtStart) { fitted, part in
      if part.value { fitted.insert(part.key) } else { fitted.remove(part.key) }
    }
    var moved = false
    for (part, node) in removable where node.isHidden == part.drawn(fitted) {
      node.isHidden.toggle()
      moved = true
    }
    return moved
  }

  private mutating func bone(_ name: String) -> SCNNode {
    if let node = bones[name] { return node }
    let node = SCNNode()
    node.name = name
    bones[name] = node
    return node
  }

  private mutating func show(_ artwork: NSImage, on plate: RobotMesh.Plate) {
    let stock = SCNPlane(width: CGFloat(plate.size[0]), height: CGFloat(plate.size[1]))
    stock.cornerRadius = 4
    stock.cornerSegmentCount = 16
    let print = SCNMaterial()
    print.lightingModel = .blinn
    print.diffuse.contents = artwork
    print.diffuse.mipFilter = .linear
    print.diffuse.maxAnisotropy = 16
    print.specular.contents = NSColor(white: 0.035, alpha: 1)
    print.shininess = 0.38
    stock.firstMaterial = print
    let node = SCNNode(geometry: stock)
    node.name = "rating_plate"
    node.simdPosition = V(plate.center[0], plate.center[1], plate.center[2])
    node.simdOrientation = simd_quatf(angle: .pi, axis: simd_normalize(V(1, 1, 0)))
    bone("Case").addChildNode(node)
  }

  static func colour(_ rgb: [Float], _ alpha: Float = 1) -> NSColor? {
    guard rgb.count >= 3 else { return nil }
    return NSColor(srgbRed: CGFloat(rgb[0]), green: CGFloat(rgb[1]), blue: CGFloat(rgb[2]), alpha: CGFloat(alpha))
  }

  private static func material(_ described: RobotMesh.Material, image: NSImage?) -> SCNMaterial {
    let m = SCNMaterial()
    m.lightingModel = .blinn
    let alpha = described.color.count == 4 ? described.color[3] : 1
    if let image {
      m.diffuse.contents = image
      m.diffuse.mipFilter = .linear
      m.diffuse.maxAnisotropy = 16
    } else {
      m.diffuse.contents = colour(described.color)
    }
    m.transparency = CGFloat(alpha)
    m.emission.contents = colour(described.emission)
    m.specular.contents = NSColor(white: CGFloat(described.specular ?? 0.2), alpha: 1)
    m.shininess = CGFloat(1 - described.roughness)
    if let reflection = described.reflection, reflection > 0 {
      m.reflective.contents = StudioFinish.studio
      m.reflective.intensity = CGFloat(reflection)
    }
    if let amount = described.softbox, amount > 0 { StudioFinish.softboxes(m, amount: amount) }
    return m
  }

  /// The brush's nominal radius exceeds its shaft's height: the passing vanes
  /// are compressed at the floor while they are drawn, so that the flat spot
  /// stays below the shaft as it turns.
  private static func bend(_ axle: [Float]) -> String {
    """
    #pragma body
    float2 up = normalize(float2(scn_node.modelTransform[0].z, scn_node.modelTransform[2].z));
    float2 p = _geometry.position.xz - float2(\(axle[0]), \(axle[2]));
    float along = dot(p, float2(up.y, -up.x));
    float contact = 1.8 - \(axle[2]) + 0.015 * along * along;
    _geometry.position.xz += up * max(0.0, contact - dot(p, up));
    """
  }
}
