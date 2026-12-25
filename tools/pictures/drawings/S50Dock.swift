// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// S5 CDZ02RR and S6 Pure CDZ12RR. Origin at the foot of the optical window, +X towards the wall.
/// Manual envelope 151 × 130 × 98 mm. The split between ramp and tower, mould
/// profiles and springs are visual estimates. This is a static display model.
@MainActor enum S50Dock {
  private typealias V = SIMD3<Float>

  static func make(s6Pure: Bool = false) -> SCNNode {
    let dock = SCNNode()
    dock.name = s6Pure ? "S6 Pure charging dock" : "S50 charging dock"
    let mm = SCNNode()
    mm.simdScale = V(repeating: 0.001)
    dock.addChildNode(mm)

    let plastic = finish(s6Pure ? 0x383c43 : 0xe9ecf0)
    let trim = finish(s6Pure ? 0x585f68 : 0xabb3be)
    let dark = finish(s6Pure ? 0x141519 : 0x252730)
    let glass = finish(0x0b0e13, reflection: 0.72)
    let nickel = finish(0x71727a, reflection: 0.94)
    func add(_ shape: SCNGeometry, _ finish: SCNMaterial, _ position: V = .zero, angle: Float = 0) {
      shape.firstMaterial = finish
      let node = SCNNode(geometry: shape)
      node.simdPosition = position
      node.simdEulerAngles.x = angle
      mm.addChildNode(node)
    }

    // Capsule section with a thin cap over the wraparound optical window.
    add(plate(51.5, 150.5, 25.75, 95, 0.55), plastic, V(26, 0, 48.5))
    add(plate(52, 151, 26, 2.2, 0.45), plastic, V(26, 0, 96.9))
    if s6Pure {
      // Narrow translucent power indicator recessed into the top plate.
      add(plate(2.4, 17.5, 1.2, 0.22, 0.08), dark, V(26, 0, 97.98))
      add(plate(1.4, 16, 0.7, 0.24, 0.09), finish(0xa6b3bc), V(26, 0, 98))
    }
    let window = surface(112, 6) { u, v in
      let arc = (u - 0.5) * 2 * (49.5 + 13 * Float.pi)
      let turn = max(0, abs(arc) - 49.5) / 26
      let x = 26 * (1 - cos(turn))
      let y = min(49.5, abs(arc)) + 26 * sin(turn)
      // The right return steps up around the mains inlet.
      let relief = arc < 0 ? 15.5 * smooth((x - 15) / 8) : 0
      let bottom = 10.5 + relief
      return V(x, arc < 0 ? -y : y, 95.85 - (95.85 - bottom) * v)
    }
    add(window, glass)
    // Mains inlet and two pins, lying in the XZ plane.
    add(plate(12.6, 20.6, 6.3, 0.7, 0.2), trim, V(26, -74.98, 15), angle: .pi / 2)
    add(plate(10.3, 18.4, 5.15, 0.8, 0.2), dark, V(26, -75, 15), angle: .pi / 2)
    for z: Float in [10.8, 19.2] {
      add(plate(2, 2, 1, 0.25, 0.08), nickel, V(26, -75.375, z), angle: .pi / 2)
    }

    // Curved lip, twin raised shoulders and a shallow channel for the castor.
    let sole = NSBezierPath()
    sole.flatness = 0.035
    sole.move(to: NSPoint(x: 26, y: 75.5))
    sole.line(to: NSPoint(x: -50, y: 75.5))
    sole.curve(to: NSPoint(x: -78, y: 0), controlPoint1: NSPoint(x: -65.46, y: 75.5),
      controlPoint2: NSPoint(x: -78, y: 41.7))
    sole.curve(to: NSPoint(x: -50, y: -75.5), controlPoint1: NSPoint(x: -78, y: -41.7),
      controlPoint2: NSPoint(x: -65.46, y: -75.5))
    sole.line(to: NSPoint(x: 26, y: -75.5))
    sole.close()
    add(SCNShape(path: sole, extrusionDepth: 1.25), plastic, V(0, 0, 1.125))
    // Keep the matte finish just above the 1.75 mm sole so the
    // two finishes cannot alternate through the castor groove.
    let rampBase: Float = s6Pure ? 1.81 : 1.72
    let rampRise: Float = s6Pure ? 6.39 : 6.48
    let ramp = surface(64, 104) { u, v in
      let t = (v - 0.5) * Float.pi
      let y = 75.4 * sin(t)
      let length = 75.7 + 28 * cos(t)
      let x = 26 - length * (1 - u)
      let inner = simd_length(SIMD2(max(0, x + 40), max(0, abs(y) - 14)))
      let bevel = 13 - 12 * smooth((x + 14) / 40)
      let shoulder = smooth(u * length / 21) * smooth((75.4 - abs(y)) / bevel)
      let profile = shoulder * smooth((inner - 10) / 10)
      return V(x, y, rampBase + rampRise * profile)
    }
    if s6Pure {
      // Textured ABS on the ramp gives a diffuse finish under the shoes.
      let rampFinish = finish(0x44484e)
      rampFinish.shaderModifiers = nil
      rampFinish.specular.contents = NSColor(white: 0.07, alpha: 1)
      add(ramp, rampFinish)
    } else {
      add(ramp, plastic)
    }

    // Spring shoes. Their 80 mm spacing matches the pads in the S50 SDF.
    for sign: Float in [-1, 1] {
      let y = 40 * sign
      add(plate(15.8, 8.5, 2.5, 0.5, 0.18), trim, V(-44, y, 8.1))
      add(plate(14, 6.6, 2, 0.5, 0.15), dark, V(-44, y, 8.2))
      add(plate(12.8, 6.6, 2.8, 5.6, 0.35), plastic, V(-44, y, 8.4), angle: .pi / 2)
      add(plate(13.2, 7, 3, 4.8, 0.25), nickel, V(-44, y, 8.5), angle: .pi / 2)

      // Grippy runners and narrow mat attachment slots on the underside.
      add(plate(61, 11, 5.5, 1.2, 0.3), dark, V(-23, 63 * sign, 0.6))
      add(plate(10, 1.8, 0.9, 0.4, 0.15), dark, V(-33, 47 * sign, 0.44))
    }
    add(plate(14, 139, 7, 1.4, 0.35), dark, V(31, 0, 0.7))
    add(plate(48, 54, 13, 0.25, 0.08), trim, V(-39, 0, 0.48))
    add(plate(47, 53, 12.5, 0.31, 0.08), plastic, V(-39, 0, 0.44))
    add(plate(30, 104, 4, 0.25, 0.06), trim, V(7, 0, 0.5))
    add(plate(29, 103, 3.5, 0.32, 0.06), plastic, V(7, 0, 0.48))
    let label = SCNNode(geometry: SCNPlane(width: 96, height: 24))
    let ink = finish(0xffffff)
    ink.diffuse.contents = rating(s6Pure: s6Pure)
    label.geometry?.firstMaterial = ink
    label.simdPosition = V(7, 0, 0.24)
    label.simdEulerAngles = V(.pi, 0, -.pi / 2)
    mm.addChildNode(label)
    return dock
  }

  private static func plate(_ x: CGFloat, _ y: CGFloat, _ radius: CGFloat, _ depth: CGFloat,
    _ bevel: CGFloat) -> SCNShape {
    let path = NSBezierPath(roundedRect: NSRect(x: -x / 2, y: -y / 2, width: x, height: y),
      xRadius: radius, yRadius: radius)
    path.flatness = 0.08
    let shape = SCNShape(path: path, extrusionDepth: depth)
    shape.chamferRadius = bevel
    return shape
  }

  private static func smooth(_ t: Float) -> Float {
    let a = min(1, max(0, t))
    return a * a * (3 - 2 * a)
  }

  /// Sample a moulded surface with shared vertices and continuous normals.
  private static func surface(_ cols: Int, _ rows: Int, _ point: (Float, Float) -> V) -> SCNGeometry {
    var vertices = [SCNVector3](), normals = [SCNVector3](), faces = [Int32]()
    let step = Int32(cols + 1)
    for j in 0...rows {
      for i in 0...cols {
        let u = Float(i) / Float(cols), v = Float(j) / Float(rows)
        let du = point(min(1, u + 0.001), v) - point(max(0, u - 0.001), v)
        let dv = point(u, min(1, v + 0.001)) - point(u, max(0, v - 0.001))
        let a = Int32(vertices.count)
        vertices.append(SCNVector3(point(u, v)))
        normals.append(SCNVector3(simd_normalize(simd_cross(du, dv))))
        if i < cols, j < rows {
          faces += [a, a + 1, a + step, a + step, a + 1, a + step + 1]
        }
      }
    }
    return SCNGeometry(sources: [SCNGeometrySource(vertices: vertices), SCNGeometrySource(normals: normals)],
      elements: [SCNGeometryElement(indices: faces, primitiveType: .triangles)])
  }

  private static func finish(_ rgb: Int, reflection: CGFloat = 0) -> SCNMaterial {
    let material = SCNMaterial()
    material.lightingModel = .blinn
    material.diffuse.contents = NSColor(srgbRed: CGFloat(rgb >> 16) / 255,
      green: CGFloat((rgb >> 8) & 255) / 255, blue: CGFloat(rgb & 255) / 255, alpha: 1)
    material.specular.contents = NSColor(white: reflection == 0 ? 0.23 : 0.48, alpha: 1)
    material.shininess = reflection == 0 ? 0.38 : 0.85
    if reflection > 0 {
      material.reflective.contents = StudioFinish.studio
      material.reflective.intensity = reflection
    }
    StudioFinish.softboxes(material, amount: reflection > 0 ? 0.095 : 0.06)
    return material
  }

  // S5 and S6 Pure manuals, Basic Parameters. No individual device identifiers.
  private static func rating(s6Pure: Bool) -> NSImage {
    NSImage(size: NSSize(width: 768, height: 192), flipped: false) { rect in
      NSColor(srgbRed: 0.91, green: 0.93, blue: 0.94, alpha: 1).setFill()
      rect.fill()
      let ink = NSColor(white: 0.32, alpha: 1)
      func line(_ value: String, _ x: CGFloat, _ y: CGFloat, _ size: CGFloat) {
        (value as NSString).draw(at: CGPoint(x: x, y: y), withAttributes: [
          .font: NSFont.systemFont(ofSize: size, weight: .medium), .foregroundColor: ink])
      }
      line("roborock", 8, 136, 42)
      line(s6Pure ? "CDZ12RR" : "CDZ02RR", 610, 142, 30)
      ink.setFill()
      NSRect(x: 8, y: 126, width: 752, height: 2).fill()
      line("Dock Charger", 8, 74, 26)
      line(s6Pure ? "28 W" : "42 W", 8, 25, 23)
      line("Input       100–240 V ~ 50–60 Hz", 350, 74, 23)
      line(s6Pure ? "Output     20 V ⎓ 1.2 A" : "Output     20 V ⎓ 1.8 A", 350, 25, 23)
      return true
    }
  }
}
