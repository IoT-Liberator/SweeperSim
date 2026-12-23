// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// S50 underside, estimated from Korben's strip-down photos. The geometry
/// helpers work in mm. Each assembly uses its own link's coordinates so
/// the existing suspension, drive and castor joints move it.
@MainActor enum S50Underside {
  private typealias V = SIMD3<Float>

  static func install(_ kit: MechanicsKit) -> [SCNNode] {
    kit.mm(kit.chassis, .zero, "undertray").addChildNode(undertray())
    kit.wheels()
    kit.guardFrame()
    return [kit.side(0)]
  }

  static func wheels(_ kit: MechanicsKit, dark: Bool) {
    func mount(_ node: SCNNode, _ name: String, on link: String, scale: V) {
      node.name = name
      node.simdScale = scale * 0.001
      kit.nodes[link]?.addChildNode(node)
    }
    let wheel = driveWheel()
    for side in ["left", "right"] {
      mount(wheel.clone(), "drive_tread", on: "wheel_" + side, scale: kit.tyreScale)
      let gearbox = SCNNode()
      let s: Float = side == "left" ? 1 : -1
      box(gearbox, V(64, 10, 43), V(2, 16 * s, 0), graphite, 4)
      axle(gearbox, 23, 10, V(0, 16 * s, 0), graphite)
      axle(gearbox, 12, 2, V(0, 21 * s, 0), rubber)
      mount(gearbox, "drive_gearbox", on: "hub_" + side, scale: kit.tyreScale)
    }
    let forkFinish = dark ? graphite : absWhite
    let fork = SCNNode(), roller = SCNNode()
    disk(fork, 19.3, 5, V(0, 0, 3), forkFinish)
    box(fork, V(18, 30, 12), V(5, 0, -3), forkFinish, 5)
    for s: Float in [-1, 1] {
      box(fork, V(22, 6, 14), V(-5, 8.5 * s, -6), forkFinish, 2)
      axle(fork, 5.3, 6, V(-9, 8.5 * s, -12.5), forkFinish)
      axle(fork, 2.4, 1.2, V(-9, 11.6 * s, -12.5), steel)
    }
    axle(roller, 12.5, 10, .zero, rubber)
    axle(roller, 7.5, 10.4, .zero, graphite)
    box(roller, V(0.25, 8, 1.5), V(12.45, 0, 0), graphite, 0.1)
    mount(fork, "caster_cradle", on: "caster_fork", scale: kit.casterScale)
    mount(roller, "caster_roller", on: "caster_wheel", scale: kit.casterScale)
  }

  private static func material(_ rgb: Int, _ shine: CGFloat = 0.12) -> SCNMaterial {
    let m = SCNMaterial()
    m.lightingModel = .blinn
    m.diffuse.contents = NSColor(srgbRed: CGFloat(rgb >> 16) / 255,
      green: CGFloat(rgb >> 8 & 255) / 255, blue: CGFloat(rgb & 255) / 255, alpha: 1)
    m.specular.contents = NSColor(white: shine, alpha: 1)
    m.shininess = 0.38
    return m
  }

  private static let absWhite = material(0xE9ECF0)
  private static let liner = material(0xB4BDC5)
  private static let cage = material(0xCBCBC7)
  private static let rubber = material(0x24262A, 0.045)
  private static let tread = material(0x31343A, 0.06)
  private static let graphite = material(0x434B54)
  private static let recess = material(0x11151B, 0.02)
  private static let glass = material(0x273342, 0.6)
  private static let steel = material(0xA6A39C, 0.8)
  private static let contact = material(0xD3B883, 0.85)
  private static let red = material(0xED452B)
  private static let fibre = material(0xF5F2E9)

  @discardableResult private static func add(
    _ root: SCNNode, _ shape: SCNGeometry, _ at: V, _ material: SCNMaterial
  ) -> SCNNode {
    shape.firstMaterial = material
    let node = SCNNode(geometry: shape)
    node.simdPosition = at
    root.addChildNode(node)
    return node
  }

  @discardableResult private static func box(
    _ root: SCNNode, _ size: V, _ at: V, _ material: SCNMaterial, _ bevel: Float = 0
  ) -> SCNNode {
    let shape = SCNBox(width: CGFloat(size.x), height: CGFloat(size.y), length: CGFloat(size.z),
      chamferRadius: CGFloat(bevel))
    shape.chamferSegmentCount = 2
    return add(root, shape, at, material)
  }

  @discardableResult private static func axle(
    _ root: SCNNode, _ radius: CGFloat, _ length: CGFloat, _ at: V, _ material: SCNMaterial
  ) -> SCNNode {
    let shape = SCNCylinder(radius: radius, height: length)
    shape.radialSegmentCount = radius > 15 ? 60 : 32
    return add(root, shape, at, material)
  }

  private static func disk(_ root: SCNNode, _ r: CGFloat, _ h: CGFloat, _ at: V, _ material: SCNMaterial) {
    axle(root, r, h, at, material).simdEulerAngles.x = .pi / 2
  }

  private static func wire(_ root: SCNNode, _ a: V, _ b: V, _ r: CGFloat, _ material: SCNMaterial) {
    let v = b - a
    let n = axle(root, r, CGFloat(simd_length(v)), (a + b) / 2, material)
    (n.geometry as? SCNCylinder)?.radialSegmentCount = 6
    n.simdOrientation = simd_quatf(from: V(0, 1, 0), to: simd_normalize(v))
  }

  private static func panel(
    _ root: SCNNode, _ path: NSBezierPath, _ bottom: Float, _ top: Float, _ material: SCNMaterial, bevel: CGFloat = 0.6
  ) {
    path.flatness = 0.06
    let shell = SCNShape(path: path, extrusionDepth: CGFloat(top - bottom))
    shell.chamferRadius = bevel
    let node = add(root, shell, .zero, material)
    node.simdPosition.z = bottom - Float(node.boundingBox.min.z)
  }

  private static func undertray() -> SCNNode {
    let root = SCNNode()
    func circle(_ x: CGFloat, _ y: CGFloat, _ r: CGFloat) -> NSBezierPath {
      NSBezierPath(ovalIn: NSRect(x: x - r, y: y - r, width: 2 * r, height: 2 * r))
    }
    func plate(_ x: CGFloat, _ y: CGFloat, _ w: CGFloat, _ h: CGFloat, _ radius: CGFloat) -> NSBezierPath {
      NSBezierPath(roundedRect: NSRect(x: x, y: y, width: w, height: h), xRadius: radius, yRadius: radius)
    }
    // Keep the fixed moulding behind the front shell at 9 mm travel.
    let base = circle(-1, 0, 166.25)
    let belly = NSBezierPath()
    // The rounded castor socket breaks the forward edge of the cheek.
    belly.appendArc(withCenter: .zero, radius: 151, startAngle: -110, endAngle: -8)
    belly.appendArc(withCenter: NSPoint(x: 144, y: 0), radius: 21, startAngle: -74,
      endAngle: 74, clockwise: true)
    belly.appendArc(withCenter: .zero, radius: 151, startAngle: 8, endAngle: 110)
    belly.line(to: NSPoint(x: -52, y: 112))
    belly.line(to: NSPoint(x: -96, y: 112))
    belly.curve(to: NSPoint(x: -117, y: 91), controlPoint1: NSPoint(x: -110, y: 112),
      controlPoint2: NSPoint(x: -117, y: 105))
    belly.line(to: NSPoint(x: -117, y: -91))
    belly.curve(to: NSPoint(x: -96, y: -112), controlPoint1: NSPoint(x: -117, y: -105),
      controlPoint2: NSPoint(x: -110, y: -112))
    belly.line(to: NSPoint(x: -52, y: -112))
    belly.close()
    let opening = plate(-45, -102, 71, 204, 3)
    base.append(circle(144, 0, 21).reversed)
    for layer in [base, belly] {
      layer.append(opening.reversed)
      for s: CGFloat in [-1, 1] {
        layer.append(plate(-42, 123 * s - 19, 84, 38, 5).reversed)
      }
    }
    // Counterbores on both levels of the moulding.
    for p: V in [V(108, -76, 15), V(91, 100, 15), V(37, 42, 15), V(37, -42, 15),
      V(-73, 140, 24), V(-73, -140, 24), V(-156, -12, 24)] {
      let layer = p.z == 15 ? belly : base
      layer.append(circle(CGFloat(p.x), CGFloat(p.y), 4.5).reversed)
      disk(root, 4.5, 2, p + V(0, 0, 4), graphite)
      screw(root, p + V(0, 0, 1.5))
    }
    panel(root, base, 24, 31, material(0xD4DBE1))
    panel(root, belly, 15, 25, absWhite, bevel: 1.2)
    panel(root, plate(-100, -50, 31, 100, 3), 14.8, 15.5, liner, bevel: 0.1)
    panel(root, plate(-99.6, -49.6, 30.2, 99.2, 2.7), 14.65, 15, material(0xE0E5EB), bevel: 0.1)
    label(root)
    for s: Float in [-1, 1] {
      // Deep walls in the two suspension pockets.
      box(root, V(80, 3, 32), V(0, 105 * s, 32), graphite, 1)
      for x: Float in [-40.5, 40.5] {
        box(root, V(3, 35, 38), V(x, 123 * s, 35), graphite, 1)
      }
      // The SDF supplies the XY footprint on the floor. The inset shoes
      // sit 12 mm above it to meet the matching dock contacts.
      let pad = V(136, s * 40, 15)
      box(root, V(25, 22, 3), pad, graphite, 1.4)
      box(root, V(24, 21, 4), pad, absWhite, 1.8)
      box(root, V(18, 16, 2), pad - V(0, 0, 2), contact, 0.75)
      for p in [V(155, 47 * s, 15), V(61, 150 * s, 15)] {
        let sensor = SCNNode()
        // The window looks out at the SDF position. Its electronics
        // extend inboard so the sliding bumper clears the housing.
        sensor.simdPosition = p
        sensor.simdEulerAngles.z = atan2(p.y, p.x)
        box(sensor, V(10, 30, 12), V(-2.8, 0, 5), recess, 3)
        for end: Float in [-1, 1] {
          box(sensor, V(9, 13.5, 5), V(-2.1, end * 7.1, 0.5), glass, 2)
        }
        root.addChildNode(sensor)
      }
    }
    let seat = SCNTube(innerRadius: 20, outerRadius: 21.3, height: 14)
    let inner = SCNTube(innerRadius: 19, outerRadius: 20.25, height: 10)
    add(root, inner, V(144, 0, 21), rubber).simdEulerAngles.x = .pi / 2
    add(root, seat, V(144, 0, 21), absWhite).simdEulerAngles.x = .pi / 2
    disk(root, 21, 2, V(144, 0, 32), recess)
    return root
  }

  // The repository has no label artwork. A user can show their own plate:
  // `SWEEPERSIM_LABEL_SVG` or the `LabelSVG` user default names the SVG file.
  static let plateCentre = SIMD3<Float>(-0.0845, 0, 0.0145)
  static let artwork: NSImage? = {
    guard let file = ProcessInfo.processInfo.environment["SWEEPERSIM_LABEL_SVG"]
      ?? UserDefaults.standard.string(forKey: "LabelSVG"), !file.isEmpty
    else { return nil }
    let source = URL(fileURLWithPath: file)
    guard let svg = NSImage(contentsOf: source) else { return nil }

    // The SVG's 100 × 30 mm artboard includes a 0.5 mm white margin
    // around the cut line. Render the trimmed vector at 40 pixels per mm.
    let full = NSRect(origin: .zero, size: svg.size)
    let cut = full.insetBy(dx: full.width / 200, dy: full.height / 60)
    guard let bitmap = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: 3960, pixelsHigh: 1160,
      bitsPerSample: 8, samplesPerPixel: 4, hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB,
      bytesPerRow: 0, bitsPerPixel: 0), let graphics = NSGraphicsContext(bitmapImageRep: bitmap) else { return nil }
    NSGraphicsContext.saveGraphicsState()
    defer { NSGraphicsContext.restoreGraphicsState() }
    NSGraphicsContext.current = graphics
    graphics.imageInterpolation = .high
    svg.draw(in: NSRect(origin: .zero, size: bitmap.size), from: cut, operation: .copy, fraction: 1)
    let texture = NSImage(size: bitmap.size)
    texture.addRepresentation(bitmap)
    return texture
  }()

  private static func label(_ root: SCNNode) {
    let plate = SCNNode()
    plate.simdPosition = plateCentre * 1000
    plate.simdOrientation = simd_quatf(angle: .pi, axis: simd_normalize(V(1, 1, 0)))
    root.addChildNode(plate)
    if let artwork {
      let stock = SCNPlane(width: 99, height: 29)
      stock.cornerRadius = 4
      stock.cornerSegmentCount = 16
      let printLayer = material(0xffffff, 0.035)
      printLayer.diffuse.contents = artwork
      printLayer.diffuse.mipFilter = .linear
      printLayer.diffuse.maxAnisotropy = 16
      add(plate, stock, .zero, printLayer).name = "s50_rating_label"
      return
    }
    let ink = material(0x8995A1)
    let title = SCNText(string: "Roborock S50", extrusionDepth: 0.06)
    title.font = NSFont.systemFont(ofSize: 5.2, weight: .semibold)
    title.flatness = 0.22
    add(plate, title, V(-42, 3.5, 0), ink)
    box(plate, V(84, 0.4, 0.1), V(0, 2, 0), ink)
    for (i, width) in [Float(46), 38, 42].enumerated() {
      box(plate, V(width, 0.7, 0.1), V(-42 + width / 2, -2 - 3 * Float(i), 0), liner)
    }
  }

  private static func screw(_ root: SCNNode, _ p: V) {
    disk(root, 3.4, 1.8, p + V(0, 0, 0.9), steel)
    for a: Float in [0.4, 0.4 + .pi / 2] {
      box(root, V(4.5, 1.1, 0.3), p, rubber).simdEulerAngles.z = a
    }
  }

  private static func driveWheel() -> SCNNode {
    let wheel = SCNNode()
    axle(wheel, 32.5, 21.5, .zero, rubber)
    let block = SCNBox(width: 6.4, height: 10.5, length: 2.7, chamferRadius: 0.55)
    block.chamferSegmentCount = 2
    block.firstMaterial = tread
    for s: Float in [-1, 1] {
      axle(wheel, 23.8, 1.6, V(0, s * 10.2, 0), graphite)
      axle(wheel, 21.4, 2, V(0, s * 10.1, 0), rubber)
      axle(wheel, 8.5, 2.6, V(0, s * 10.1, 0), graphite)
      axle(wheel, 4.5, 2.8, V(0, s * 10.1, 0), steel)
      // Stagger the tread by half a lug. The crowns reach the SDF radius.
      for i in 0..<24 {
        let a = (Float(i) + (s > 0 ? 0.5 : 0)) * .pi / 12
        let lug = SCNNode(geometry: block)
        lug.simdPosition = V(sin(a) * 33.55, s * 5.45, cos(a) * 33.55)
        lug.simdEulerAngles.y = a
        wheel.addChildNode(lug)
      }
      box(wheel, V(10, 1, 2.3), V(15, s * 11, 0), liner, 0.4)
    }
    return wheel
  }

  static func sideBrush(radius: Float, height: Float) -> SCNNode {
    let brush = SCNNode()
    disk(brush, 14.0, 11, V(0, 0, 10), graphite)
    disk(brush, 13.2, 7, V(0, 0, 2), absWhite)
    disk(brush, 5.2, 1.6, V(0, 0, -2), liner)
    screw(brush, V(0, 0, -3.2))
    for i in 0..<3 {
      let arm = SCNNode()
      arm.simdEulerAngles.z = Float(i) * 2 * .pi / 3 - 0.44
      brush.addChildNode(arm)
      let end = radius * 0.56
      box(arm, V(end, 5.8, 3.8), V(end / 2, 0, 0), absWhite, 1.7)
      box(arm, V(5, 7, 5), V(end - 1, 0, 0), cage, 1.5)
      for i in -10...10 {
        let t = Float(i) / 10
        let y = t * 7 + 1.5
        let tip = V(sqrt(radius * radius - y * y), y, 1 - height + Float(i % 3) * 0.28)
        wire(arm, V(end, t * 2.4, 0), tip, 0.4, i % 4 == 0 ? cage : fibre)
      }
    }
    return brush
  }

  static func brushFrame(_ root: SCNNode, dark: Bool) {
    let trim = dark ? tread : cage
    let button = dark ? graphite : absWhite
    box(root, V(4, 195, 21), V(24, 0, 24), graphite, 1)
    box(root, V(22, 199, 19), V(-33, 0, 22), graphite, 2)
    box(root, V(6, 196, 16), V(22, 0, 15), trim, 2)
    box(root, V(3, 167, 3), V(19, 0, 9), graphite, 0.8)
    box(root, V(22, 170, 15), V(-33, 0, 13), trim, 3)
    box(root, V(3, 168, 8), V(-22, 0, 7), liner, 1)
    for s: Float in [-1, 1] {
      box(root, V(68, 16, 25), V(-9, s * 93, 19.5), trim, 3.5)
      box(root, V(22, 6, 6), V(-21, s * 90, 8), rubber, 2.5)
      box(root, V(9, 21, 3), V(-36, s * 49, 5), graphite, 1)
      box(root, V(7, 12, 4), V(-36, s * 52, 4), button, 1.5)
      let arrow = NSBezierPath()
      arrow.move(to: NSPoint(x: -38, y: CGFloat(s) * 35))
      arrow.line(to: NSPoint(x: -34, y: CGFloat(s) * 35))
      arrow.line(to: NSPoint(x: -36, y: CGFloat(s) * 32))
      arrow.close()
      panel(root, arrow, 5.3, 5.7, red, bevel: 0)
      for k: Float in [0, 3, 6] {
        box(root, V(5, 1, 1.3), V(-36, s * (48 + k), 2), liner, 0.4)
      }
      wire(root, V(-21, s * 28, 4), V(3, s * 28, 0.6), 0.45, steel)
      wire(root, V(3, s * 28, 0.6), V(20, s * 28, 7), 0.45, steel)
    }
  }

  /// Nominal brush radii exceed the SDF shaft heights.
  /// Compress the passing vanes in the vertical direction at draw time.
  /// Baking this into the mesh would rotate the flat spot with the shaft.
  static func mainBrush(half: Float, radius: Float, z: Float, model: MechanicsModel) -> SCNNode {
    let root = SCNNode()
    let vane: SCNMaterial
    switch model {
    case .s50, .s6Pure: vane = red
    case .mjstg1: vane = material(0xF46922)
    }
    axle(root, 9, CGFloat(2 * half), .zero, rubber)
    let flex = """
      #pragma body
      float2 up = normalize(float2(scn_node.modelTransform[0].z, scn_node.modelTransform[2].z));
      float2 p = _geometry.position.xz;
      float along = dot(p, float2(up.y, -up.x));
      float contact = 1.8 - \(z) + 0.015 * along * along;
      _geometry.position.xz += up * max(0.0, contact - dot(p, up));
      """
    for k in 0..<6 {
      let blade = k % 2 == 0
      var vertices = [SCNVector3](), normals = [SCNVector3](), indices = [Int32]()
      for i in 0...48 {
        let y = Float(i - 24) / 24
        let a = Float(k) * .pi / 3 - abs(y) * 0.46 - 0.07
        let n = V(cos(a), 0, sin(a)), r = V(sin(a), 0, -cos(a))
        let width: Float = blade ? 2.6 : (i % 2 == 0 ? 2.1 : 3.2)
        for corner in 0...4 {
          let sign: Float = corner == 0 || corner == 3 || corner == 4 ? -1 : 1
          let top = corner == 0 || corner == 1 || corner == 4
          let length = top ? radius - (blade || i % 2 == 0 ? 0 : 1.3) : 8
          let p = V(0, y * half, 0) + r * length + n * (sign * width + (top ? 3 : 0))
          vertices.append(SCNVector3(p))
          normals.append(SCNVector3(simd_normalize(n * sign + r * (top ? 1.5 : -1))))
          if i > 0 && corner > 0 {
            let b = Int32(vertices.count - 1)
            indices += [b - 6, b - 1, b, b - 6, b, b - 5]
          }
        }
      }
      let geo = SCNGeometry(sources: [SCNGeometrySource(vertices: vertices), SCNGeometrySource(normals: normals)],
        elements: [SCNGeometryElement(indices: indices, primitiveType: .triangles)])
      geo.shaderModifiers = [.geometry: flex]
      add(root, geo, .zero, blade ? vane : tread)
    }
    return root
  }
}
