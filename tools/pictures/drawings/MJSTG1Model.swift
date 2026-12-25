// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// Mi Robot Vacuum-Mop Essential. The SDF supplies the moving frames.
/// Mouldings and G1 dock dimensions are estimates from the Xiaomi product
/// photos, the G1 manual and Robotics.ua's G1 review. Dimensions below in mm.
@MainActor enum MJSTG1Model {
  private typealias V = SIMD3<Float>

  static func install(_ kit: MechanicsKit) -> [SCNNode] {
    let front = kit.mm(kit.front, V(0, 0, -1000 * kit.centre), "g1_bumper")
    let rear = kit.mm(kit.rear, V(0, 0, -1000 * kit.centre), "g1_exhaust")
    let chassis = kit.mm(kit.chassis, .zero, "g1_chassis")
    housing(front, rear, radius: kit.radius * 1000, half: kit.half)
    lid(chassis)
    underside(chassis, kit)
    kit.wheels()
    return kit.sides.map { hub in
      let brush = kit.mm(kit.chassis, hub, "side_brush")
      sideBrush(brush, hub, kit.sweep)
      return brush
    }
  }

  private static func finish(_ rgb: Int, reflection: CGFloat = 0) -> SCNMaterial {
    let m = SCNMaterial()
    m.lightingModel = .blinn
    m.diffuse.contents = NSColor(srgbRed: CGFloat(rgb >> 16) / 255, green: CGFloat(rgb >> 8 & 255) / 255,
      blue: CGFloat(rgb & 255) / 255, alpha: 1)
    m.specular.contents = NSColor(white: reflection == 0 ? 0.14 : 0.47, alpha: 1)
    m.shininess = reflection == 0 ? 0.36 : 0.8
    if reflection > 0 {
      m.reflective.contents = StudioFinish.studio
      m.reflective.intensity = reflection
      StudioFinish.softboxes(m, amount: 0.13)
    }
    return m
  }

  private static let enamel = finish(0xedeff2, reflection: 0.055)
  private static let white = finish(0xe9ebee)
  private static let rim = finish(0xd0d5da)
  private static let inset = finish(0xadb5bd)
  private static let ink = finish(0x646e79)
  private static let carbon = finish(0x292d34)
  private static let glass = finish(0x100f16, reflection: 0.19)
  private static let nickel = finish(0x9b9da0, reflection: 0.54)
  private static let latch = finish(0xec5716)

  @discardableResult private static func add(
    _ root: SCNNode, _ shape: SCNGeometry, _ material: SCNMaterial, _ at: V = .zero
  ) -> SCNNode {
    shape.firstMaterial = material
    let node = SCNNode(geometry: shape)
    node.simdPosition = at
    root.addChildNode(node)
    return node
  }

  private static func rectangle(_ x: Float, _ y: Float, _ w: Float, _ h: Float, _ r: Float) -> NSBezierPath {
    let rect = NSRect(x: CGFloat(x - w/2), y: CGFloat(y - h/2), width: CGFloat(w), height: CGFloat(h))
    return NSBezierPath(roundedRect: rect, xRadius: CGFloat(r), yRadius: CGFloat(r))
  }

  @discardableResult private static func plate(
    _ root: SCNNode, _ path: NSBezierPath, _ z: Float, _ depth: Float, _ material: SCNMaterial, _ bevel: CGFloat = 0
  ) -> SCNNode {
    path.flatness = 0.045
    let shape = SCNShape(path: path, extrusionDepth: CGFloat(depth))
    shape.chamferRadius = bevel
    let node = add(root, shape, material)
    node.simdPosition.z = z - Float(node.boundingBox.min.z)
    return node
  }

  @discardableResult private static func box(
    _ root: SCNNode, _ pos: V, _ size: V, _ material: SCNMaterial, _ bevel: CGFloat = 0
  ) -> SCNNode {
    let shape = SCNBox(width: CGFloat(size.x), height: CGFloat(size.y), length: CGFloat(size.z),
      chamferRadius: bevel)
    shape.chamferSegmentCount = 3
    return add(root, shape, material, pos)
  }

  private static func rod(_ root: SCNNode, _ a: V, _ b: V, _ r: CGFloat, _ material: SCNMaterial) {
    let shape = SCNCylinder(radius: r, height: CGFloat(simd_length(b - a)))
    shape.radialSegmentCount = 12
    add(root, shape, material, (a + b) / 2).simdOrientation =
      simd_quatf(from: V(0, 1, 0), to: simd_normalize(b - a))
  }

  // Batches the vent dimples and the cylindrical strips of the front optics.
  private struct Skin {
    var p = [SCNVector3](), n = [SCNVector3](), ids = [Int32]()
    mutating func strip(_ count: Int, _ edge: (Float) -> (V, V, V)) {
      for j in 0...count {
        let (a, b, normal) = edge(Float(j) / Float(count))
        let i = Int32(p.count)
        p += [SCNVector3(a), SCNVector3(b)]
        n += [SCNVector3(normal), SCNVector3(normal)]
        if j != 0 { ids += [i-2, i, i-1, i-1, i, i+1] }
      }
    }
    var geometry: SCNGeometry {
      SCNGeometry(sources: [SCNGeometrySource(vertices: p), SCNGeometrySource(normals: n)],
        elements: [SCNGeometryElement(indices: ids, primitiveType: .triangles)])
    }
  }

  private static func housing(_ front: SCNNode, _ rear: SCNNode, radius r: Float, half: Float) {
    let profile: [(Float, Float)] = [(163, 14.35), (r-3, 14.35), (r-1.6, 14.5), (r-0.8, 16),
      (r-0.8, 76), (r-1.2, 78), (r-2, 79.6), (r-3.5, 80.8), (r-5, 81.2),
      (r-7, 81.2), (r-8, 80.3), (r-9, 77), (163, 76), (163, 14.35)]
    for (node, centre) in [(front, Float(0)), (rear, Float.pi)] {
      var wall = Skin()
      for ((u, z), (v, h)) in zip(profile, profile.dropFirst()) {
        wall.strip(160) { s in
          let a = centre + (2 * s - 1) * (half - 0.017)
          let axis = V(cos(a), sin(a), 0), up = V(0, 0, 1)
          return (axis * u + up * z, axis * v + up * h, simd_normalize(axis * (h-z) - up * (v-u)))
        }
      }
      add(node, wall.geometry, enamel)
      for s: Float in [-1, 1] {
        let x: Float = node === front ? 3.8 : -3.8
        box(node, V(x, s * 168, 47), V(2, 11, 64), white, 0.8)
        box(node, V(x, s * 168, 16), V(2, 11, 4), rim, 0.8)
      }
    }
    // Continuous smoked receiver window and a lower scuff strip. Rounded
    // ends are laid out by arc length around the moving bumper.
    func band(_ width: Float, _ height: Float, _ z: Float, _ radius: Float, _ material: SCNMaterial) {
      var band = Skin()
      let corner = height / 2, flat = width / 2 - corner
      band.strip(240) { s in
        let t = -cos(s * .pi) * width / 2, a = t / radius
        let normal = V(cos(a), sin(a), 0)
        let d = max(0, abs(t) - flat)
        let h = sqrt(max(0, corner * corner - d * d))
        return (normal * radius + V(0, 0, z-h), normal * radius + V(0, 0, z+h), normal)
      }
      add(front, band.geometry, material)
    }
    band(448, 29, 46, r - 0.55, ink)
    band(446, 27, 46, r - 0.25, glass)
    band(436, 11, 21, r - 0.48, inset)
    band(434, 10, 21, r, white)

    var vents = Skin(), bevels = Skin()
    for row in -4...4 {
      let span = 28 - (row * row) / 5
      for col in -span...span {
        let a = Float.pi + (Float(col) + Float(abs(row) % 2) / 2) * 4.7 / r
        let axis = V(cos(a), sin(a), 0), across = V(-sin(a), cos(a), 0)
        let p = axis * (r - 0.68) + V(0, 0, 47 + Float(row) * 4)
        func edge(_ u: Float) -> V { across * cos(u * 2 * .pi) + V(0, 0, sin(u * 2 * .pi)) }
        vents.strip(10) { (p + edge($0) * 1.21, p, axis) }
        bevels.strip(10) {
          let dir = edge($0)
          return (p + dir * 1.52 + axis * 0.32, p + dir * 1.2, simd_normalize(axis - dir))
        }
      }
    }
    add(rear, bevels.geometry, inset)
    add(rear, vents.geometry, carbon)
  }

  private static func lid(_ root: SCNNode) {
    // Chamfered front and rear panels split at the hinge, plus a recessed
    // finger pull opposite the long, silver two-key control.
    plate(root, rectangle(0, 0, 328, 328, 164), 23, 55, rim, 0.8)
    plate(root, rectangle(0, 0, 333, 333, 166.5), 77, 3.5, ink, 0.5)
    let front = NSBezierPath(), rear = NSBezierPath()
    front.appendArc(withCenter: .zero, radius: 165.5, startAngle: -60, endAngle: 60)
    front.close()
    rear.appendArc(withCenter: .zero, radius: 165.5, startAngle: 60.5, endAngle: 173.5)
    rear.appendArc(withCenter: NSPoint(x: -169, y: 0), radius: 19, startAngle: 76,
      endAngle: -76, clockwise: true)
    rear.appendArc(withCenter: .zero, radius: 165.5, startAngle: 186.5, endAngle: 299.5)
    rear.close()
    plate(root, front, 79, 3, white, 0.55)
    plate(root, rear, 79, 3, enamel, 0.55)
    plate(root, rectangle(-157, 0, 16, 36, 8), 79.7, 1, inset, 0.35)
    plate(root, rectangle(121, 0, 39, 21.5, 10.75), 81.5, 0.67, ink, 0.12)
    plate(root, rectangle(121, 0, 37.7, 20.2, 10.1), 81.8, 0.49, white, 0.1)
    plate(root, rectangle(121, 0, 35.6, 18.1, 9.05), 82, 0.38, inset, 0.14)
    // Home icon and power symbol, upright with the bumper facing up.
    let housing: [V] = [V(128, -3, 82.4), V(125, -3, 82.4), V(125, 3, 82.4),
      V(128, 3, 82.4), V(128, 4, 82.4), V(131.5, 0, 82.4), V(128, -4, 82.4)]
    for (a, b) in zip(housing, housing.dropFirst()) { rod(root, a, b, 0.42, carbon) }
    let ring = NSBezierPath()
    ring.appendArc(withCenter: NSPoint(x: 113, y: 0), radius: 4.1, startAngle: 26, endAngle: 334)
    ring.appendArc(withCenter: NSPoint(x: 113, y: 0), radius: 3.2, startAngle: 334, endAngle: 26, clockwise: true)
    ring.close()
    plate(root, ring, 82.38, 0.12, carbon)
    box(root, V(115.8, 0, 82.43), V(4.3, 0.9, 0.13), carbon)
    // Low relief Mi monogram on the rear hatch.
    let mark = SCNNode()
    mark.simdPosition = V(-110, 0, 82.06)
    mark.simdEulerAngles.z = -.pi / 2
    root.addChildNode(mark)
    let glyph = NSBezierPath()
    glyph.move(to: NSPoint(x: -9, y: -6))
    glyph.line(to: NSPoint(x: -9, y: 6))
    glyph.line(to: NSPoint(x: -1, y: 6))
    glyph.curve(to: NSPoint(x: 4, y: 1), controlPoint1: NSPoint(x: 2, y: 6), controlPoint2: NSPoint(x: 4, y: 4))
    glyph.line(to: NSPoint(x: 4, y: -6))
    glyph.line(to: NSPoint(x: 1, y: -6))
    glyph.line(to: NSPoint(x: 1, y: 1))
    glyph.curve(to: NSPoint(x: -1, y: 3), controlPoint1: NSPoint(x: 1, y: 2.5), controlPoint2: NSPoint(x: 0.5, y: 3))
    glyph.line(to: NSPoint(x: -6, y: 3))
    glyph.line(to: NSPoint(x: -6, y: -6))
    glyph.close()
    plate(mark, glyph, -0.1, 0.16, inset)
    box(mark, V(-2.5, -2.5, 0), V(2.6, 7, 0.16), inset)
    box(mark, V(7.5, 0, 0), V(3, 12, 0.16), inset)
  }

  private static func underside(_ root: SCNNode, _ kit: MechanicsKit) {
    let tray = rectangle(0, 0, 330, 330, 165)
    let guardWidth = kit.width + 39
    tray.append(rectangle(kit.roller.x - 8, 0, 66, guardWidth, 3).reversed)
    tray.append(rectangle(118, 0, 43, 43, 21.5).reversed)
    for s: Float in [-1, 1] {
      tray.append(rectangle(0, 125 * s, 79, 33, 5).reversed)
      box(root, V(0, 125 * s, 21), V(78, 32, 3), carbon, 1)
      for x: Float in [-36, 36] {
        box(root, V(x, 125 * s, 19), V(6, 32, 9), rim, 2)
      }
      // Charging shoes and paired cliff detectors.
      plate(root, rectangle(119, 43*s, 24, 27, 3), 12, 4, inset, 0.6)
      plate(root, rectangle(119, 43*s, 23, 26, 3), 11.6, 3, white, 0.6)
      plate(root, rectangle(119, 43*s, 16, 20, 1), 11, 1.6, nickel, 0.45)
      for pos in [V(145, 46*s, 14), V(61, 150*s, 14)] {
        let sensor = SCNNode()
        sensor.simdPosition = pos
        sensor.simdEulerAngles.z = atan2(pos.y, pos.x)
        root.addChildNode(sensor)
        box(sensor, V(-1, 0, 1), V(10, 28, 4), carbon, 1.9)
        for t: Float in [-1, 1] {
          box(sensor, V(-1, t*6.8, 0), V(8.5, 12.5, 3), glass, 1.4)
        }
      }
      let p = kit.sides[s > 0 ? 0 : 1]
      plate(root, rectangle(p.x, p.y, 37, 37, 18.5), 13, 3, rim, 1)
      // Slots in the rear skirt receive the removable mop bracket.
      box(root, V(-53, 134*s, 14), V(7, 26, 3), ink, 0.9)
      box(root, V(-53, 134*s, 13), V(5, 18, 3), rim, 0.7)
      for q in [V(117, 75*s, 14), V(-52, 107*s, 14), V(-92, 48*s, 14)] {
        plate(root, rectangle(q.x, q.y, 8, 8, 4), 13.8, 1, ink)
        plate(root, rectangle(q.x, q.y, 6, 6, 3), 13.5, 1, nickel)
        for a: Float in [0.5, 0.5 + .pi/2] {
          box(root, q - V(0, 0, 0.55), V(4, 1, 0.2), carbon).simdEulerAngles.z = a
        }
      }
    }
    plate(root, tray, 14, 11, white, 0.85)
    let socket = SCNTube(innerRadius: 19.5, outerRadius: 22.5, height: 10)
    add(root, socket, rim, V(118, 0, 18)).simdEulerAngles.x = .pi / 2
    let frame = SCNNode()
    frame.simdPosition = V(kit.roller.x, 0, 0)
    root.addChildNode(frame)
    let half = kit.width / 2
    // G1-specific cassette with two bright retaining clips and a black squeegee.
    box(frame, V(-31, 0, 13), V(19, guardWidth-3, 11), rim, 1.8)
    box(frame, V(-22, 0, 9), V(4, kit.width, 10), carbon, 1)
    box(frame, V(22, 0, 14), V(6, guardWidth-2, 14), rim, 1.6)
    for s: Float in [-1, 1] {
      box(frame, V(-7, (half+9.5)*s, 14), V(64, 18, 15), rim, 2.4)
      for y: Float in [4, 8, 12] {
        box(frame, V(-1, (half+y)*s, 6.5), V(44, 1.2, 1.2), white, 0.5)
      }
      box(frame, V(-34, 40*s, 8), V(10, 12, 4), ink, 0.9)
      box(frame, V(-34, 37*s, 6), V(8, 5, 6), latch, 0.9)
      rod(frame, V(-21, 28*s, 5), V(0, 28*s, 0.7), 0.5, nickel)
      rod(frame, V(0, 28*s, 0.7), V(21, 28*s, 7), 0.5, nickel)
    }
    rating(root, at: V(-38, 0, 13.8), dock: false)
  }

  // Both G1 sweeps pass under the front corners of the main roller. The
  // cranked arms drop earlier than on the S50, with the tufts near the floor.
  private static func sideBrush(_ root: SCNNode, _ hub: V, _ radius: Float) {
    let hand: Float = hub.y > 0 ? 1 : -1
    plate(root, rectangle(0, 0, 30, 30, 15), 2, 8, ink, 1)
    plate(root, rectangle(0, 0, 27, 27, 13.5), -1.5, 6, white, 2.5)
    plate(root, rectangle(0, 0, 9.5, 9.5, 4.75), -2.3, 1.5, nickel, 0.5)
    for angle: Float in [0, .pi/2] {
      box(root, V(0, 0, -2.35), V(5.5, 1.4, 0.2), carbon).simdEulerAngles.z = angle
    }
    let fibre = finish(0xebe8df)
    for j in 0..<3 {
      let arm = SCNNode()
      arm.simdEulerAngles.z = Float(j) * 2 * .pi / 3 + hand * 0.27
      root.addChildNode(arm)
      let collar = radius * 0.53
      let a = V(9, -hand * 3, 1), b = V(22, hand * 2, -1), c = V(collar, hand * 2, 3.8 - hub.z)
      rod(arm, a, b, 2.6, white)
      rod(arm, b, c, 2.45, white)
      add(arm, SCNSphere(radius: 2.6), white, b)
      box(arm, c, V(4.5, 6, 4.8), rim, 1.3)
      for i in -10...10 {
        let t = Float(i) / 10
        let y = t * 7 - hand * 2
        let tip = V(sqrt(radius * radius - y * y), y, 0.7 - hub.z + Float(i % 3) * 0.12)
        rod(arm, c + V(0, t * 2.3, 0), tip, 0.38, i % 4 == 0 ? white : fibre)
      }
    }
  }

  private static func rating(_ root: SCNNode, at position: V, dock: Bool) {
    let label = NSImage(size: NSSize(width: 720, height: 240), flipped: false) { rect in
      NSColor(white: 0.91, alpha: 1).setFill()
      rect.fill()
      func printLine(_ text: String, _ y: CGFloat, _ size: CGFloat) {
        (text as NSString).draw(at: NSPoint(x: 18, y: y), withAttributes: [
          .font: NSFont.systemFont(ofSize: size, weight: .medium), .foregroundColor: NSColor.darkGray])
      }
      printLine("mi   Mi Robot Vacuum-Mop Essential", 175, 36)
      NSRect(x: 18, y: 158, width: 684, height: 2).fill()
      printLine(dock ? "Charging Dock                G1" : "Model                             MJSTG1", 108, 27)
      printLine(dock ? "Rated output                   20 V ⎓ 1.2 A" : "Rated voltage                 14.4 V ⎓", 65, 27)
      printLine(dock ? "Xiaomi Communications Co., Ltd." : "Rated power                   25 W", 22, 27)
      return true
    }
    let stock = SCNPlane(width: 90, height: 30)
    stock.cornerRadius = 3
    let material = finish(0xffffff)
    material.diffuse.contents = label
    material.diffuse.mipFilter = .linear
    let axis = simd_normalize(V(1, dock ? -1 : 1, 0))
    add(root, stock, material, position).simdOrientation = simd_quatf(angle: .pi, axis: axis)
  }

  /// G1 station, looking toward −X. Shallow centre channel for the swivel wheel.
  static func dock() -> SCNNode {
    let root = SCNNode(), mm = SCNNode()
    root.name = "G1_dock"
    root.addChildNode(mm)
    mm.simdScale = V(repeating: 0.001)
    plate(mm, rectangle(0, 0, 126, 145, 10), 1.3, 2, white, 0.65)
    let ramp = NSBezierPath()
    ramp.move(to: NSPoint(x: -62, y: -27))
    ramp.line(to: NSPoint(x: -25, y: -26))
    ramp.appendArc(withCenter: NSPoint(x: -25, y: 0), radius: 26, startAngle: -90, endAngle: 90)
    ramp.line(to: NSPoint(x: -62, y: 27))
    ramp.line(to: NSPoint(x: -62, y: 62))
    ramp.appendArc(withCenter: NSPoint(x: -53, y: 62), radius: 9, startAngle: 180, endAngle: 90, clockwise: true)
    ramp.line(to: NSPoint(x: 53, y: 71))
    ramp.appendArc(withCenter: NSPoint(x: 53, y: 62), radius: 9, startAngle: 90, endAngle: 0, clockwise: true)
    ramp.line(to: NSPoint(x: 62, y: -62))
    ramp.appendArc(withCenter: NSPoint(x: 53, y: -62), radius: 9, startAngle: 0, endAngle: -90, clockwise: true)
    ramp.line(to: NSPoint(x: -53, y: -71))
    ramp.appendArc(withCenter: NSPoint(x: -53, y: -62), radius: 9, startAngle: -90, endAngle: -180, clockwise: true)
    ramp.close()
    plate(mm, ramp, 2.6, 5.2, white, 2.3)
    plate(mm, rectangle(42, 0, 42, 144, 9), 2.5, 85.5, white, 1.5)
    plate(mm, rectangle(42, 0, 42, 144, 9), 87.6, 0.6, inset, 0.15)
    plate(mm, rectangle(42, 0, 42, 144, 9), 88.1, 1.9, enamel, 0.5)
    // The smoke-coloured emitter panel wraps both front corners.
    plate(mm, rectangle(32, 0, 23, 144.7, 9.4), 25, 62, glass, 1.1)
    for s: Float in [-1, 1] {
      let y = s * 43
      plate(mm, rectangle(-35, y, 17, 12, 2), 7.6, 0.4, inset)
      plate(mm, rectangle(-35, y, 15, 10, 1), 7.8, 0.4, carbon)
      box(mm, V(-35, y, 8), V(14, 9, 6), nickel, 2.9)
      box(mm, V(43, s*72, 7), V(5, 1, 9), ink, 0.49)
      plate(mm, rectangle(-31, s*58, 46, 11, 5.5), 0, 2.1, carbon, 0.6)
    }
    plate(mm, rectangle(43, 0, 38, 130, 3), 0.8, 2, inset, 0.5)
    plate(mm, rectangle(43, 0, 37, 129, 3), 0.5, 1, white, 0.3)
    plate(mm, rectangle(50, 0, 13, 127, 2), 0, 1.1, carbon, 0.25)
    rating(mm, at: V(7, 0, 1.1), dock: true)
    return root
  }
}
