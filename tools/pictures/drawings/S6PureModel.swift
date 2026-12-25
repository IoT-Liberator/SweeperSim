// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// Black S6 Pure (a08). The common SDF links carry the same Roborock
/// mechanisms as the S50. Surface profiles and the paired key are based
/// on the S6 Pure product photos and the four views in Valetudo's gallery.
/// Coordinates below are millimetres, +X towards the front bumper.
@MainActor enum S6PureModel {
  private typealias V = SIMD3<Float>

  static func install(_ kit: MechanicsKit) -> [SCNNode] {
    let housing = S50Housing(s6Pure: true)
    housing.shell(front: kit.front, rear: kit.rear, radius: kit.radius, half: kit.half, centre: kit.centre)
    if let turret = kit.turret, let cap = kit.cap {
      let head = turret.simdPosition
      let deck = housing.lidSupport(on: kit.chassis, head: head, radius: kit.headRadius)
      lid(deck, scannerX: head.x * 1000, radius: kit.headRadius * 1000)
      housing.scanner(on: turret, radius: kit.headRadius)
      housing.cap(on: cap, radius: kit.capRadius, thickness: kit.capThickness)
    }
    kit.wheels(dark: true)
    kit.guardFrame(dark: true)
    tray(kit.mm(kit.chassis, .zero, "undertray"), roller: kit.roller.x)
    return kit.sides.map { hub in
      let brush = kit.mm(kit.chassis, hub, "side_brush")
      sideBrush(brush, radius: kit.sweep, height: hub.z)
      return brush
    }
  }

  static func dock() -> SCNNode {
    let dock = S50Dock.make(s6Pure: true)
    dock.simdPosition.x = 0.013
    return dock
  }

  private static func material(_ rgb: Int, sheen: CGFloat = 0.14, reflection: Float = 0) -> SCNMaterial {
    let m = SCNMaterial()
    m.lightingModel = .blinn
    m.diffuse.contents = NSColor(srgbRed: CGFloat(rgb >> 16) / 255, green: CGFloat(rgb >> 8 & 255) / 255,
      blue: CGFloat(rgb & 255) / 255, alpha: 1)
    m.specular.contents = NSColor(white: sheen, alpha: 1)
    m.shininess = 0.46
    if reflection > 0 { StudioFinish.softboxes(m, amount: reflection) }
    return m
  }

  private static let absBlack = material(0x383c43, sheen: 0.09)
  private static let edge = material(0x25282f)
  private static let recess = material(0x090b0f, sheen: 0.03)
  private static let chrome = material(0x979fa6, sheen: 0.62, reflection: 0.38)
  private static let window = material(0x202838, sheen: 0.48, reflection: 0.16)
  private static let pad = material(0xd0b27a, sheen: 0.8, reflection: 0.35)

  @discardableResult private static func add(
    _ root: SCNNode, _ shape: SCNGeometry, _ position: V, _ finish: SCNMaterial
  ) -> SCNNode {
    shape.firstMaterial = finish
    let node = SCNNode(geometry: shape)
    node.simdPosition = position
    root.addChildNode(node)
    return node
  }

  private static func box(
    _ root: SCNNode, _ at: V, _ size: V, _ finish: SCNMaterial, _ bevel: CGFloat = 0, yaw: Float = 0
  ) {
    let part = SCNBox(width: CGFloat(size.x), height: CGFloat(size.y), length: CGFloat(size.z), chamferRadius: bevel)
    part.chamferSegmentCount = 3
    add(root, part, at, finish).simdEulerAngles.z = yaw
  }

  private static func oval(_ x: Float, _ y: Float, _ r: Float) -> NSBezierPath {
    NSBezierPath(ovalIn: NSRect(x: CGFloat(x - r), y: CGFloat(y - r),
      width: CGFloat(2 * r), height: CGFloat(2 * r)))
  }

  private static func rect(_ x: Float, _ y: Float, _ w: Float, _ h: Float, _ r: CGFloat) -> NSBezierPath {
    let bounds = NSRect(x: CGFloat(x - w / 2), y: CGFloat(y - h / 2), width: CGFloat(w), height: CGFloat(h))
    return NSBezierPath(roundedRect: bounds, xRadius: r, yRadius: r)
  }

  private static func mould(
    _ root: SCNNode, _ path: NSBezierPath, _ bottom: Float, _ top: Float, _ finish: SCNMaterial, _ bevel: CGFloat = 0
  ) {
    path.flatness = 0.045
    path.windingRule = .evenOdd
    let shape = SCNShape(path: path, extrusionDepth: CGFloat(top - bottom))
    shape.chamferRadius = bevel
    let node = add(root, shape, .zero, finish)
    node.simdPosition.z = bottom - Float(node.boundingBox.min.z)
  }

  private static func disk(_ root: SCNNode, _ at: V, _ radius: CGFloat, _ height: CGFloat, _ finish: SCNMaterial) {
    let cylinder = SCNCylinder(radius: radius, height: height)
    cylinder.radialSegmentCount = radius > 15 ? 96 : 32
    add(root, cylinder, at, finish).simdEulerAngles.x = .pi / 2
  }

  private static func lid(_ root: SCNNode, scannerX x: Float, radius: Float) {
    let surface = material(0x393c42, sheen: 0.17, reflection: 0.036)
    let gloss = material(0x181b20, sheen: 0.46, reflection: 0.17)
    let deck = oval(0, 0, 163)
    let hole = radius + 1
    deck.append(oval(x, 0, hole).reversed)
    mould(root, deck, 77, 80, surface, 0.66)

    // The hinge line bends around the scanner, then sweeps back to a
    // point at each edge. A thin dark joint separates the satin panels.
    let h = CGFloat(x), endAngle = 90 + asin(24 / CGFloat(hole)) * 180 / .pi
    let jointStart = sqrt(hole * hole - 24 * 24)
    for sign: CGFloat in [-1, 1] {
      let wing = NSBezierPath()
      wing.move(to: NSPoint(x: h - 24, y: 162 * sign))
      wing.line(to: NSPoint(x: h - 3, y: 137 * sign))
      wing.curve(to: NSPoint(x: h, y: 127 * sign), controlPoint1: NSPoint(x: h - 1, y: 134 * sign),
        controlPoint2: NSPoint(x: h, y: 131 * sign))
      wing.appendArc(withCenter: NSPoint(x: h, y: 0), radius: CGFloat(hole), startAngle: 90 * sign,
        endAngle: endAngle * sign, clockwise: sign < 0)
      wing.close()
      mould(root, wing, 79.79, 80.32, gloss, 0.16)
      box(root, V(x - 24, Float(sign) * (162 + jointStart) / 2, 80.26), V(0.78, 162 - jointStart, 0.16), recess)
    }
    let collar = oval(x, 0, radius + 3)
    collar.append(oval(x, 0, radius - 0.2).reversed)
    mould(root, collar, 79.95, 80.63, recess, 0.26)

    let brand = SCNText(string: "roborock", extrusionDepth: 0.12)
    brand.font = NSFont.systemFont(ofSize: 7.7, weight: .medium)
    brand.flatness = 0.025
    let word = add(root, brand, V(x - 12.5, -102, 80.36), material(0xd5d8da))
    let b = word.boundingBox
    word.pivot = SCNMatrix4MakeTranslation((b.min.x + b.max.x) / 2, (b.min.y + b.max.y) / 2, 0)
    word.simdEulerAngles.z = -.pi / 2
    word.simdScale.x = 1.29

    let keys = SCNNode()
    keys.name = "s6_pure_controls"
    keys.simdPosition = V(124, 0, 80)
    keys.simdEulerAngles.z = -.pi / 2
    root.addChildNode(keys)
    mould(keys, rect(0, 0, 45, 17.8, 8.9), -0.2, 0.36, edge, 0.24)
    mould(keys, rect(0, 0, 43, 16.2, 8.1), 0.24, 0.59, recess, 0.14)
    mould(keys, rect(0, 0, 41.8, 15, 7.5), 0.49, 1, gloss, 0.24)
    box(keys, V(0, 0, 1.03), V(0.37, 14.5, 0.14), recess)
    let led = material(0xe4f1ff)
    led.emission.contents = NSColor(srgbRed: 0.6, green: 0.71, blue: 1, alpha: 1)
    let power = NSBezierPath()
    power.appendArc(withCenter: NSPoint(x: -11, y: 0), radius: 4, startAngle: 123, endAngle: 417)
    power.appendArc(withCenter: NSPoint(x: -11, y: 0), radius: 2.95, startAngle: 417, endAngle: 123, clockwise: true)
    power.close()
    mould(keys, power, 1, 1.14, led)
    box(keys, V(-11, 2.4, 1.06), V(1, 4.5, 0.14), led)
    box(keys, V(11, -3, 1.06), V(6.7, 1, 0.14), led)
    for s: Float in [-1, 1] {
      box(keys, V(11 + s * 2.9, -1.08, 1.06), V(1, 4.6, 0.14), led)
      box(keys, V(11 + s * 2.1, 2.05, 1.06), V(6.1, 1, 0.14), led, yaw: -s * 0.70)
    }
  }

  private static func tray(_ root: SCNNode, roller: Float) {
    // The rear shallow shelf receives the optional mop. Only the bare tray
    // and its attachment sockets are modelled here.
    let base = oval(-2, 0, 166.5)
    let pan = NSBezierPath()
    pan.appendArc(withCenter: .zero, radius: 151, startAngle: -110, endAngle: -8)
    pan.appendArc(withCenter: NSPoint(x: 144, y: 0), radius: 21, startAngle: -74, endAngle: 74, clockwise: true)
    pan.appendArc(withCenter: .zero, radius: 151, startAngle: 8, endAngle: 110)
    pan.line(to: NSPoint(x: -52, y: 122))
    pan.line(to: NSPoint(x: -82, y: 122))
    pan.curve(to: NSPoint(x: -96, y: 106), controlPoint1: NSPoint(x: -91, y: 122),
      controlPoint2: NSPoint(x: -96, y: 118))
    pan.line(to: NSPoint(x: -96, y: -106))
    pan.curve(to: NSPoint(x: -82, y: -122), controlPoint1: NSPoint(x: -96, y: -118),
      controlPoint2: NSPoint(x: -91, y: -122))
    pan.line(to: NSPoint(x: -52, y: -122))
    pan.close()
    base.append(oval(144, 0, 21).reversed)
    for layer in [base, pan] {
      layer.append(rect(roller - 9.5, 0, 71, 204, 3).reversed)
      for s: Float in [-1, 1] {
        layer.append(rect(0, 123 * s, 84, 38, 5).reversed)
      }
    }

    for p: V in [V(107, 77, 15), V(107, -77, 15), V(52, 94, 15), V(52, -94, 15),
      V(-48, 132, 15), V(-48, -132, 15), V(-96, 128, 24), V(-96, -128, 24),
      V(-145, 57, 24), V(-145, -57, 24)] {
      (p.z == 15 ? pan : base).append(oval(p.x, p.y, 4.3).reversed)
      disk(root, p + V(0, 0, 4), 4.35, 2, recess)
      screw(root, p + V(0, 0, 1.65), edge)
    }
    mould(root, base, 24, 31, material(0x303339), 0.6)
    mould(root, pan, 15, 25, absBlack, 1.1)

    for s: Float in [-1, 1] {
      box(root, V(0, s * 105, 32), V(79, 3, 32), edge, 1)
      for x: Float in [-40.5, 40.5] {
        box(root, V(x, s * 123, 35), V(3, 35, 38), recess, 1)
      }
      box(root, V(-60, s * 140, 23.8), V(2, 29, 1), recess)
      box(root, V(-64, s * 130, 23), V(15, 10, 4), edge, 1)
      box(root, V(-64, s * 130, 21), V(10, 6, 1), recess, 0.48)
      box(root, V(136, s * 40, 15.1), V(25, 23, 3.8), recess, 1.5)
      box(root, V(136, s * 40, 14), V(23, 21, 3.2), edge, 1)
      box(root, V(136, s * 40, 13), V(18, 17.5, 2), pad, 0.92)
      for p in [V(155, s * 47, 15), V(61, s * 150, 15)] {
        let sensor = SCNNode()
        sensor.simdPosition = p
        sensor.simdEulerAngles.z = atan2(p.y, p.x)
        root.addChildNode(sensor)
        box(sensor, V(-3, 0, 4.8), V(12, 32, 13), recess, 3.9)
        for t: Float in [-1, 1] {
          box(sensor, V(-2.7, t * 7.3, 0), V(10, 13.8, 4.8), window, 2.2)
          box(sensor, V(-1, t * 7.3, -2.37), V(0.65, 8, 0.18), edge)
        }
      }
    }
    let ring = SCNTube(innerRadius: 19.5, outerRadius: 21.3, height: 14)
    add(root, ring, V(144, 0, 21), recess).simdEulerAngles.x = .pi / 2
    disk(root, V(144, 0, 32), 21, 2, recess)
    labels(root)
  }

  /// Generic service and specification plates. No serial numbers or codes.
  private static func labels(_ root: SCNNode) {
    func plate(_ x: Float, _ w: CGFloat, _ h: CGFloat, _ light: Bool, _ title: String, _ details: [String]) {
      let stock = material(0xffffff, sheen: 0.035)
      let image = NSImage(size: NSSize(width: w * 9, height: h * 9), flipped: false) { rect in
        NSColor(white: light ? 0.9 : 0.34, alpha: 1).setFill()
        rect.fill()
        let ink = NSColor(white: light ? 0.22 : 0.86, alpha: 1)
        func printLine(_ text: String, _ y: CGFloat, _ size: CGFloat, _ weight: NSFont.Weight) {
          (text as NSString).draw(at: NSPoint(x: 23, y: rect.height - y), withAttributes: [
            .font: NSFont.systemFont(ofSize: size, weight: weight), .foregroundColor: ink])
        }
        printLine(title, 55, 34, .semibold)
        ink.setFill()
        NSRect(x: 23, y: rect.height - 70, width: rect.width - 46, height: 2).fill()
        for (i, line) in details.enumerated() {
          printLine(line, 114 + CGFloat(i) * 36, 24, .regular)
        }
        return true
      }
      stock.diffuse.contents = image
      stock.diffuse.mipFilter = .linear
      let panel = SCNPlane(width: w, height: h)
      panel.cornerRadius = 3
      let node = add(root, panel, V(x, 0, 14.75), stock)
      node.simdOrientation = simd_quatf(angle: .pi, axis: simd_normalize(V(1, 1, 0)))
    }
    plate(-61, 104, 29, true, "roborock     S6 Pure", [
      "Robot vacuum cleaner                     14.4 V ⎓     58 W",
      "Rechargeable lithium-ion battery     5200 mAh",
      "Charging dock    CDZ11RR  /  CDZ12RR",
    ])
    plate(92, 130, 42, false, "Care and maintenance", [
      "Switch off the robot before cleaning the brushes.",
      "Clean the main brush every week. Remove hair from both ends.",
      "Remove hair and dust from the side brush and swivel wheel.",
      "Wipe the cliff sensors and charging contacts with a soft dry cloth.",
    ])
  }

  private static func screw(_ root: SCNNode, _ p: V, _ finish: SCNMaterial) {
    disk(root, p + V(0, 0, 0.86), 3.25, 1.72, finish)
    for angle: Float in [0.35, 0.35 + .pi / 2] {
      box(root, p, V(4.2, 1.05, 0.34), recess, 0.14, yaw: angle)
    }
  }

  /// Five moulded elastomer fingers. The bend is part of the rotating
  /// assembly. Each tip trails the hub and descends to the floor.
  private static func sideBrush(_ root: SCNNode, radius: Float, height: Float) {
    let rubber = material(0x44484e, sheen: 0.2)
    disk(root, V(0, 0, 10), 14, 11, edge)
    disk(root, V(0, 0, 2), 12.8, 7, rubber)
    disk(root, V(0, 0, -1.92), 7.4, 1.2, edge)
    disk(root, V(0, 0, -2.37), 4.9, 0.9, recess)
    screw(root, V(0, 0, -3.2), chrome)

    // Loft an elliptical section along the curved spine of one arm. The
    // section flattens and narrows from the stiff root to the flexible lip.
    var vertices = [SCNVector3](), normals = [SCNVector3](), faces = [Int32]()
    let segments = 32, sides = 12
    for i in 0...segments {
      let t = Float(i) / Float(segments)
      let reach = 9 + (radius - 9) * t
      let angle = -0.17 * t * t
      let direction = V(cos(angle), sin(angle), 0)
      let span = V(-direction.y, direction.x, 0)
      let centre = direction * reach + V(0, 0, 1.4 - (height + 0.47) * t * t)
      let taper: Float = i == segments ? 0.15 : 1
      let width = (1.55 + 2.25 * pow(1 - t, 3)) * taper
      let depth = (2.65 - 1.76 * t) * taper
      for j in 0..<sides {
        let a = Float(j) * 2 * .pi / Float(sides)
        let vertical = V(0, 0, sin(a))
        let lateral = span * cos(a)
        vertices.append(SCNVector3(centre + lateral * width + vertical * depth))
        normals.append(SCNVector3(simd_normalize(lateral / width + vertical / depth)))
        let v = Int32(i * sides + j), next = Int32(i * sides + (j + 1) % sides)
        let step = Int32(sides)
        if i > 0 { faces += [v - step, next - step, v, next - step, next, v] }
      }
    }
    let finger = SCNGeometry(sources: [SCNGeometrySource(vertices: vertices), SCNGeometrySource(normals: normals)],
      elements: [SCNGeometryElement(indices: faces, primitiveType: .triangles)])
    finger.firstMaterial = rubber
    for i in 0..<5 {
      let arm = SCNNode(geometry: finger)
      arm.name = "s6_pure_finger"
      arm.simdEulerAngles.z = Float(i) * 2 * .pi / 5 + 0.12
      root.addChildNode(arm)
    }
  }
}
