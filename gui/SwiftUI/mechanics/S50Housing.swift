// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

private typealias V = SIMD3<Float>
private let tau = 2 * Float.pi

/// Turn a radial section around Z. The perimeter, silver trim, buttons and
/// scanner use the same construction. All dimensions in this file are mm.
private struct Surface {
  var positions = [SCNVector3]()
  var normals = [SCNVector3]()
  var indices = [Int32]()

  mutating func strip(_ steps: Int, _ edge: (Float) -> (V, V, V)) {
    for step in 0...steps {
      let (a, b, normal) = edge(Float(step) / Float(steps))
      let i = Int32(positions.count)
      positions.append(SCNVector3(a))
      positions.append(SCNVector3(b))
      normals.append(SCNVector3(normal))
      normals.append(SCNVector3(normal))
      if step > 0 { indices += [i - 2, i, i - 1, i - 1, i, i + 1] }
    }
  }

  mutating func turn(_ section: [(Float, Float)], _ start: Float, _ end: Float) {
    let count = max(1, Int(ceil((end - start) * min(38, section.map { $0.0 }.max()! + 5))))
    for ((r, z), (s, h)) in zip(section, section.dropFirst()) {
      strip(count) { fraction in
        let angle = start + fraction * (end - start)
        let axis = V(cos(angle), sin(angle), 0)
        let up = V(0, 0, 1)
        return (axis * r + up * z, axis * s + up * h, simd_normalize(axis * (h - z) - up * (s - r)))
      }
    }
  }

  /// A capsule cut into a cylinder, including the bevel, inner wall and
  /// curved floor. Use a shared angular interval for each band of slots.
  mutating func pocket(_ inset: inout Surface, radius: Float, arc: ClosedRange<Float>,
    z: ClosedRange<Float>, width: Float, height: Float, depth: Float, bevel: Float) {
    let mid = (arc.lowerBound + arc.upperBound) / 2
    let cz = (z.lowerBound + z.upperBound) / 2
    let hw = width / 2, hh = height / 2, corner = min(hw, hh)
    let side = (arc.upperBound - mid) * radius
    let top = z.upperBound - cz
    // Walk the rounded opening counterclockwise in unwrapped (arc length, height).
    func edge(_ steps: Int, _ contour: (Float) -> (SIMD2<Float>, SIMD2<Float>)) {
      func ring(_ u: Float) -> (SIMD2<Float>, SIMD2<Float>, SIMD2<Float>) {
        let (q, n) = contour(u)
        let centre = q * SIMD2(hw - corner, hh - corner)
        return (q * SIMD2(side, top), centre + n * corner, n)
      }
      func point(_ p: SIMD2<Float>, _ d: Float) -> V {
        let a = mid + p.x / radius
        return V((radius - d) * cos(a), (radius - d) * sin(a), cz + p.y)
      }
      strip(steps) { u in
        let (o, p, _) = ring(u)
        return (point(o, 0), point(p, 0), simd_normalize(point(p, 0) - V(0, 0, cz + p.y)))
      }
      strip(steps) { u in
        let (_, p, n) = ring(u)
        let a = mid + p.x / radius
        let radial = V(cos(a), sin(a), 0)
        let wall = V(sin(a) * n.x, -cos(a) * n.x, -n.y)
        return (point(p, 0), point(p - n * bevel, depth), simd_normalize(radial * bevel + wall * depth))
      }
      inset.strip(steps) { u in
        let (_, p, n) = ring(u)
        let q = p - n * bevel
        let a = mid + q.x / radius
        return (point(q, depth), point(SIMD2(q.x, 0), depth), V(cos(a), sin(a), 0))
      }
    }
    let count = Int(ceil(side * 0.6))
    for i in 0..<4 {
      let x: Float = i == 0 || i == 3 ? 1 : -1
      let y: Float = i < 2 ? 1 : -1
      let corner = SIMD2(x, y)
      let axis = i % 2 == 0 ? SIMD2(x, 0) : SIMD2(0, y)
      edge(i % 2 == 0 ? 1 : count) { u in
        (axis + (corner - axis) * (2 * u - 1), axis)
      }
      edge(8) { u in
        let t = (Float(i) + u) * Float.pi / 2
        return (corner, SIMD2(cos(t), sin(t)))
      }
    }
  }

  @discardableResult func add(to parent: SCNNode, _ material: SCNMaterial, at centre: V = .zero) -> SCNNode {
    var sources = [SCNGeometrySource(vertices: positions), SCNGeometrySource(normals: normals)]
    if material.diffuse.contents is NSImage {
      let uv = positions.map { CGPoint(x: 0.5 + $0.x / 324, y: 0.5 - $0.y / 324) }
      sources.append(SCNGeometrySource(textureCoordinates: uv))
    }
    let shape = SCNGeometry(sources: sources, elements: [SCNGeometryElement(indices: indices, primitiveType: .triangles)])
    shape.firstMaterial = material
    let node = SCNNode(geometry: shape)
    node.simdPosition = centre
    parent.addChildNode(node)
    return node
  }
}

/// The S50 and S6 Pure share the bumper, scanner and lower housing layout.
/// Their SDF links supply the moving frames. Finishes are photographic estimates.
@MainActor final class S50Housing {
  private let s6Pure: Bool
  private let plastic, rim, alloy, seam, red: SCNMaterial
  private let graphite = finish(0x424956)
  private let glass = finish(0x070b12, 0.48, 0.19)
  private let ink = finish(0x545e68)
  private let deck = SCNNode(), bumper = SCNNode(), exhaust = SCNNode()
  private let emitter = finish(0x340a04, 0.45)

  init(s6Pure: Bool = false) {
    self.s6Pure = s6Pure
    plastic = s6Pure ? Self.finish(0x35383e, 0.23, 0.022) : Self.finish(0xe9ecf0, 0.26, 0.055)
    rim = Self.finish(s6Pure ? 0x23252b : 0xdce1e6)
    alloy = Self.finish(s6Pure ? 0x969493 : 0x9ca6b1, 0.62, 0.48)
    seam = Self.finish(s6Pure ? 0x101217 : 0x87919b)
    red = Self.finish(s6Pure ? 0xa72115 : 0xf33b20, 0.34)
  }

  func illuminate(_ on: Bool) {
    emitter.emission.contents = on ? NSColor.white : NSColor.black
    red.emission.contents = on ? NSColor(srgbRed: 0.6, green: 0.08, blue: 0, alpha: 1) : NSColor.black
  }

  private static func finish(_ rgb: Int, _ shine: CGFloat = 0.16, _ reflection: CGFloat = 0) -> SCNMaterial {
    let m = SCNMaterial()
    m.lightingModel = .blinn
    m.diffuse.contents = NSColor(srgbRed: CGFloat(rgb >> 16) / 255, green: CGFloat(rgb >> 8 & 255) / 255,
      blue: CGFloat(rgb & 255) / 255, alpha: 1)
    m.specular.contents = NSColor(white: shine, alpha: 1)
    m.shininess = 0.52
    if reflection > 0 {
      m.reflective.contents = StudioFinish.studio
      m.reflective.intensity = reflection
      StudioFinish.softboxes(m, amount: reflection > 0.3 ? 0.38 : 0.12)
    }
    return m
  }

  private func mm(_ parent: SCNNode, _ origin: V = .zero) -> SCNNode {
    let node = SCNNode()
    node.simdScale = V(repeating: 0.001)
    node.simdPosition = origin
    parent.addChildNode(node)
    return node
  }

  private func turn(_ node: SCNNode, _ material: SCNMaterial, _ section: [(Float, Float)],
    at origin: V = .zero, from start: Float = 0, to end: Float = tau) {
    var surface = Surface()
    surface.turn(section, start, end)
    surface.add(to: node, material, at: origin)
  }

  func shell(front: SCNNode, rear: SCNNode, radius: Float, half: Float, centre: Float) {
    let r = radius * 1000
    // The front skirt travels with the bumper, the rear stays on the chassis.
    let f = mm(front, V(0, 0, -centre)), b = mm(rear, V(0, 0, -centre))
    let start = -half + 0.012, end = half - 0.012
    let back = tau - half - 0.01, side = half + 0.01
    let skirt: [(Float, Float)] = [(166, 14), (r - 1.4, 14), (r, 15.4), (r, 20.7),
      (r - 0.5, 21.3), (r - 2, 22.4), (r - 2, 24), (166, 24), (166, 14)]
    turn(f, plastic, skirt, from: start, to: end)
    turn(b, rim, [(166, 14), (r - 1, 14), (r, 15), (r, 24), (166, 24), (166, 14)], from: side, to: back)
    // Finish the exposed ends on either side of the bumper travel gap.
    for sign: Float in [-1, 1] {
      box(f, rim, V(2.6, sign * (r - 5.7), 19), V(1, 9.5, 9.9))
      box(b, rim, V(-2.2, sign * (r - 5.7), 19), V(1, 9.5, 9.9))
      box(bumper, rim, V(2.6, sign * (r - 6.4), 50), V(1, 8.8, 52))
      box(exhaust, rim, V(-2.2, sign * (r - 5.7), 50), V(1, 11, 52))
      box(exhaust, seam, V(-3, sign * (r - 9), 45), V(6, 3, 60))
    }
    f.addChildNode(bumper)
    b.addChildNode(exhaust)
    // Sloping shoulder, then an inset shelf beneath the lid.
    for (node, outer, a, z) in [(bumper, r - 2, start, end), (exhaust, r, side, back)] {
      turn(node, plastic, [(outer, 72), (outer - 1, 76.5), (outer - 1.65, 77.3),
        (outer - 3.2, 77.3), (outer - 3.2, 75.4), (165, 75.4), (165, 24)], from: a, to: z)
      turn(node, alloy, [(outer - 3.2, 76.1), (outer - 3.8, 76.6), (161, 76.6)], from: a, to: z)
    }
    // Radiused front receiver, vertical wall sensor and their dark optical beds.
    var face = Surface(), windows = Surface()
    let w = r - 2
    face.turn([(w, 24), (w, 72)], start, -1.42)
    face.turn([(w, 24), (w, 72)], -1.24, -0.18)
    face.turn([(w, 24), (w, 72)], 0.18, end)
    face.turn([(w, 64), (w, 72)], -1.42, -1.24)
    face.pocket(&windows, radius: w, arc: -1.42 ... -1.24, z: 24...64, width: 19, height: 38, depth: 5.2, bevel: 1.9)
    face.turn([(w, 24), (w, 32)], -0.18, 0.18)
    face.pocket(&windows, radius: w, arc: -0.18...0.18, z: 32...72,
      width: s6Pure ? 59 : 54, height: s6Pure ? 10 : 12, depth: 2.4, bevel: 1.6)
    face.add(to: bumper, plastic)
    windows.add(to: bumper, glass)

    var panel = Surface(), slots = Surface(), grooves = Surface()
    let pi = Float.pi
    panel.turn([(r, 24), (r, 72)], side, pi - 0.86)
    panel.turn([(r, 24), (r, 72)], pi + 0.86, back)
    // Two seven-row vents flank shallow blind slots, all following the shell.
    for row in -4...4 {
      let y = 48 + Float(row) * 5.25
      let level: ClosedRange<Float> = (row == -4 ? 24 : y - 2.625)...(row == 4 ? 72 : y + 2.625)
      let taper = Float(row * row) * 0.9
      panel.pocket(&grooves, radius: r, arc: (pi - 0.34)...(pi + 0.34), z: level,
        width: 105 - taper * 1.7, height: 2.4, depth: 0.9, bevel: 0.44)
      for sign: Float in [-1, 1] {
        for j in 0...1 {
          let angle = pi + sign * (0.47 + Float(j) * 0.26)
          let arc = (angle - 0.13)...(angle + 0.13)
          if abs(row) == 4 {
            panel.pocket(&grooves, radius: r, arc: arc, z: level, width: 31, height: 2.4, depth: 0.9, bevel: 0.44)
          } else {
            panel.pocket(&slots, radius: r, arc: arc, z: level, width: 43 - taper, height: 2.7, depth: 2.2, bevel: 0.33)
          }
        }
      }
    }
    panel.add(to: exhaust, plastic)
    grooves.add(to: exhaust, Self.finish(s6Pure ? 0x22262e : 0xbfc6ce))
    slots.add(to: exhaust, s6Pure ? seam : graphite)
  }

  func lidSupport(on chassis: SCNNode, head: SIMD3<Float>, radius: Float) -> SCNNode {
    let trim = V(head.x * 1000, head.y * 1000, 0)
    let r = radius * 1000
    let top = mm(chassis)
    top.addChildNode(deck)
    turn(top, graphite, [(165, 16), (165, 22)])
    // Fixed scanner well surrounds the independently moving head.
    turn(top, rim, [(0, 47), (r - 2, 47), (r, 50), (r, 78), (r - 1, 80.16), (0, 80.16)], at: trim)
    turn(top, graphite, [(r - 3, 80), (r - 3, 80.4), (0, 80.4)], at: trim)
    // Set the backing inside the receiver even at full bumper compression.
    let backing: Float = s6Pure ? 160 : 161
    turn(deck, seam, [(backing, 16), (backing, 76.4), (0, 76.4)])
    turn(deck, alloy, [(165.2, 76.2), (165.2, 76.48), (152, 76.48)])
    return deck
  }

  func cover(on chassis: SCNNode, head: SIMD3<Float>, radius: Float) {
    let deck = lidSupport(on: chassis, head: head, radius: radius)
    let trim = V(head.x * 1000, head.y * 1000, 0)
    let r = radius * 1000
    let enamel = Self.finish(0xe8ecf1, 0.32, 0.075)
    let lid = NSImage(size: NSSize(width: 768, height: 768), flipped: false) { rect in
      NSGradient(starting: NSColor(white: 0.99, alpha: 1), ending: NSColor(white: 0.9, alpha: 1))?
        .draw(in: rect, angle: -55)
      // Occlusion immediately around the scanner well.
      let scale = rect.width / 324
      let centre = NSPoint(x: rect.midX + CGFloat(trim.x) * scale, y: rect.midY)
      let shade = NSColor(srgbRed: 0.10, green: 0.16, blue: 0.23, alpha: 1)
      NSGradient(colors: [0.24, 0.095, 0.026, 0].map { shade.withAlphaComponent($0) })?
        .draw(fromCenter: centre, radius: 48 * scale, toCenter: centre, radius: 71 * scale, options: [])
      return true
    }
    enamel.diffuse.contents = lid
    turn(deck, enamel, [(0, 77), (161.7, 77), (162.4, 77.65), (162.4, 79.35),
      (161.8, 80), (0, 80)])
    turn(deck, alloy, [(53.5, 80), (53, 80.35), (r + 1.2, 80.35), (r + 0.8, 80)], at: trim)
    for sign: Float in [-1, 1] {
      let edge = sqrt(162 * 162 - trim.x * trim.x)
      let centre = V(trim.x, sign * (edge + r) / 2, 80.21)
      box(deck, seam, centre, V(0.78, edge - r, 0.38))
    }
    for i in -1...1 { button(i) }

    let text = SCNText(string: "roborock", extrusionDepth: 0.12)
    text.font = NSFont.systemFont(ofSize: 6.7, weight: .light)
    text.flatness = 0.035
    text.firstMaterial = seam
    let brand = SCNNode(geometry: text)
    let bounds = brand.boundingBox
    brand.pivot = SCNMatrix4MakeTranslation((bounds.min.x + bounds.max.x) / 2, bounds.min.y, 0)
    brand.simdPosition = V(-143, 0, 80.03)
    brand.simdEulerAngles.z = -.pi / 2
    brand.simdScale.x = 1.26
    deck.addChildNode(brand)
  }

  private func box(_ parent: SCNNode, _ material: SCNMaterial, _ position: V, _ size: V, _ angle: Float = 0) {
    let shape = SCNBox(width: CGFloat(size.x), height: CGFloat(size.y), length: CGFloat(size.z),
      chamferRadius: min(0.2, CGFloat(size.min() / 2)))
    shape.firstMaterial = material
    let node = SCNNode(geometry: shape)
    node.simdPosition = position
    node.simdEulerAngles.z = angle
    parent.addChildNode(node)
  }

  private func button(_ index: Int) {
    let key = SCNNode()
    key.simdPosition = V(index == 0 ? 121 : 117, Float(index) * 30, 80)
    key.simdEulerAngles.z = -.pi / 2
    deck.addChildNode(key)
    let r: Float = index == 0 ? 9.4 : 7
    turn(key, seam, [(r + 0.5, 0), (r, 0.28), (0, 0.28)])
    turn(key, rim, [(r - 0.35, 0.27), (r - 0.35, 0.7), (r - 0.8, 1.03), (0, 1.03)])
    func line(_ p: Float, _ q: Float, _ x: Float, _ y: Float, _ color: SCNMaterial) {
      box(key, color, V(p, q, 1.06), V(x, y, 0.12))
    }
    func stroke(_ r: Float, _ w: Float, _ a: Float, _ b: Float, _ color: SCNMaterial) {
      turn(key, color, [(r, 1.11), (r - w, 1.11)], from: a, to: b)
    }
    switch index {
    case 0:
      let light = Self.finish(0xf9fcff)
      light.emission.contents = NSColor(white: 0.76, alpha: 1)
      stroke(8.7, 1.1, 0, tau, light)
      stroke(4.5, 0.9, 2.05, tau + 1.09, ink)
      line(0, 2.6, 0.93, 5.5, ink)
    case 1:
      for i: Float in [-1, 1] {
        line(i * 2.9, 0, 0.65, 6.1, ink)
        line(0, i * 2.9, 6.1, 0.65, ink)
      }
      line(1.7, -1.7, 3.5, 3.5, ink)
    default:
      stroke(3.1, 0.7, .pi, tau, ink)
      line(0, 0.2, 6.2, 0.7, ink)
      line(0, -3.4, 0.7, 2, ink)
      for i: Float in [-1, 1] { line(i * 1.8, 1.55, 0.7, 2.5, ink) }
    }
  }

  func scanner(on parent: SCNNode, radius: Float) {
    let rotor = mm(parent)
    let r = radius * 1000 - 5
    var shell = Surface(), lenses = Surface()
    shell.turn([(0, -7.7), (r, -7.7), (r, -6.9)], 0, tau)
    // With 3 mm cap travel the central underside is still at 91.5 mm.
    shell.turn([(r, 2.85), (r, 3.15), (0, 3.15)], 0, tau)
    for i in 0..<2 {
      let a = Float(i) * Float.pi
      shell.pocket(&lenses, radius: r, arc: (a - 0.35)...(a + 0.35), z: -6.9...2.85,
        width: 19, height: 8.8, depth: 3, bevel: 1.5)
      shell.turn([(r, -6.9), (r, 2.85)], a + 0.35, a + .pi - 0.35)
    }
    shell.add(to: rotor, red)
    let lens = lenses.add(to: rotor, emitter)
    if s6Pure { lens.name = "scanner_emitter" }
  }

  func cap(on parent: SCNNode, radius: Float, thickness: Float) {
    let cap = mm(parent, V(0, 0, thickness / 2))
    let r = radius * 1000
    turn(cap, plastic, [(0, -2), (r - 4.5, -2), (r - 4.5, -4.7), (r - 0.6, -4.7), (r, -4), (r, -2.6), (r - 2.8, 0), (0, 0)])
    for i in 0..<3 {
      let a = Float(i) * tau / 3
      box(cap, plastic, V((r - 2.5) * cos(a), (r - 2.5) * sin(a), -10.3), V(4, 4.5, 12.5), a)
    }
    // Subtle raised Z on the stationary cover, independent of the spinning rotor.
    for sign: Float in [-1, 1] {
      box(cap, rim, V(sign * 6, 0, 0.04), V(1.2, 15, 0.17))
      box(cap, rim, V(-sign * 6.68, 0, 0.04), V(0.42, 15, 0.18))
    }
    box(cap, rim, V(0, 0, 0.04), V(18.5, 1.2, 0.18), -0.86)
  }
}

/// Broad studio panels reflected in the enamel, spun trim and dark optical
/// glass. Evaluate per fragment so highlights travel as the viewer orbits.
@MainActor enum StudioFinish {
  /// Panoramic strip lights move across the glass and metal as the view orbits.
  static let studio = NSImage(size: NSSize(width: 256, height: 128), flipped: false) { rect in
    let levels: [CGFloat] = [0.09, 0.16, 0.92, 0.1, 0.55, 0.1, 0.8, 0.15, 0.88, 0.15, 0.85, 0.12, 0.09]
    NSGradient(colors: levels.map { NSColor(white: $0, alpha: 1) })?.draw(in: rect, angle: 0)
    NSGradient(colors: [.darkGray, .clear, .clear, .darkGray])?.draw(in: rect, angle: 90)
    return true
  }

  static func softboxes(_ material: SCNMaterial, amount: Float) {
    material.shaderModifiers = [.surface: """
      #pragma body
      float3 ray = reflect(-_surface.view, _surface.normal);
      float u = ray.x - 0.38 * ray.z;
      float wide = 1.0 - smoothstep(0.022, 0.115, abs(u - 0.13));
      float strip = 1.0 - smoothstep(0.012, 0.048, abs(u + 0.57));
      float3 sky = float3(0.83, 0.91, 1.0) * (0.25 + 0.75 * abs(ray.y));
      _surface.emission.rgb += sky * (wide + strip + 0.14 * max(ray.y, 0.0)) * \(amount);
      """]
  }
}
