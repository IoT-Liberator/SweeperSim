// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

struct OrbitCamera: Equatable {
  var yaw = -0.83, elevation = 0.59, zoom = 1.0
  var label = false

  static func overhead(underside: Bool) -> OrbitCamera {
    let yaw = underside ? 0 : -Double.pi
    return OrbitCamera(yaw: yaw, elevation: underside ? -.pi / 2 : .pi / 2)
  }

  mutating func orbit(_ horizontal: Double, _ vertical: Double) {
    yaw += horizontal
    elevation = min(.pi / 2, max(-.pi / 2, elevation + vertical))
  }

  mutating func scale(_ factor: Double) {
    zoom = min(SharedData.modelZoomMax, max(SharedData.modelZoomMin, zoom * factor))
  }
}

/// The robot in its studio: lights, contact shadow and camera.
@MainActor final class MechanicsStage {
  private typealias V = SIMD3<Float>
  let scene = SCNScene()
  let lens = SCNNode()
  private let robot: MechanicsRig
  private let shadow = SCNNode()

  init(robot: MechanicsRig, dark: Bool) {
    self.robot = robot
    let world = scene.rootNode
    world.addChildNode(robot.root)

    let camera = SCNCamera()
    camera.zNear = 0.35
    camera.zFar = 2.2
    lens.camera = camera
    world.addChildNode(lens)

    func light(_ kind: SCNLight.LightType, _ power: CGFloat, _ temperature: CGFloat, _ position: V, shadows: Bool = false) {
      let node = SCNNode()
      let source = SCNLight()
      source.type = kind
      source.intensity = power
      source.temperature = temperature
      node.light = source
      node.simdPosition = position
      if kind == .directional {
        node.simdOrientation = simd_quatf(from: V(0, 0, 1), to: simd_normalize(position))
      }
      if shadows {
        node.simdPosition = V(0, 0, -1.1) + simd_normalize(position)
        source.castsShadow = true
        source.automaticallyAdjustsShadowProjection = false
        source.orthographicScale = 0.38
        source.zNear = 0.45
        source.zFar = 1.55
        source.shadowMapSize = CGSize(width: 1536, height: 1536)
        source.shadowSampleCount = 16
        source.shadowRadius = 4
        source.shadowColor = NSColor(white: 0, alpha: 0.62)
      }
      lens.addChildNode(node)
    }
    // Camera-relative fill keeps the bottom plate readable at negative tilt.
    light(.ambient, 246, 7000, .zero)
    light(.directional, 510, 6100, V(-0.54, 0.59, 0.61), shadows: true)
    light(.omni, 255, 7550, V(0.65, 0.04, -0.54))
    light(.directional, 280, 6600, V(0.1, 0.87, -0.56))

    let studio = robot.backdrop.map { $0.map(Self.rgb) } ?? [0x505c6e, 0x2d3949, 0x19212f]
    let colours = dark ? studio : [0xf3f6fa, 0xdce3ec, 0xbfcbd9]
    let background = NSImage(size: NSSize(width: 1024, height: 768), flipped: false) { rect in
      let stops = colours.map { rgb in
        NSColor(srgbRed: CGFloat(rgb >> 16) / 255, green: CGFloat(rgb >> 8 & 255) / 255,
          blue: CGFloat(rgb & 255) / 255, alpha: 1)
      }
      NSGradient(colors: stops)?.draw(in: rect, relativeCenterPosition: NSPoint(x: -0.06, y: 0.22))
      return true
    }
    scene.background.contents = background
    // A feathered contact shadow on a transparent ground plane. The orbit
    // removes it at grazing angles so it can never hide the mechanism.
    let falloff: [CGFloat] = [0.95, 0.85, 0.80, 0.79, 0.55, 0.12, 0.05, 0]
    let image = NSImage(size: NSSize(width: 384, height: 384), flipped: false) { rect in
      let shades = falloff.map { NSColor(srgbRed: 0.025, green: 0.034, blue: 0.06, alpha: $0) }
      NSGradient(colors: shades)?.draw(fromCenter: NSPoint(x: rect.midX, y: rect.midY), radius: 0,
        toCenter: NSPoint(x: rect.midX, y: rect.midY), radius: rect.midX, options: [])
      return true
    }
    let mat = SCNMaterial()
    mat.lightingModel = .constant
    mat.diffuse.contents = image
    mat.writesToDepthBuffer = false
    let diameter = CGFloat(robot.radius) * 2
    let shape = SCNPlane(width: diameter * 1.44, height: diameter * 1.44)
    shape.firstMaterial = mat
    shadow.geometry = shape
    shadow.castsShadow = false
    shadow.renderingOrder = -1
    shadow.simdPosition = V(0, 0, -0.001)
    world.addChildNode(shadow)
  }

  private static func rgb(_ colour: [Float]) -> Int {
    colour.reduce(0) { $0 << 8 | Int(($1 * 255).rounded()) }
  }

  func frame(_ orbit: OrbitCamera, aspect: Double) {
    let a = Float(orbit.yaw), e = Float(orbit.elevation)
    let right = V(-sin(a), cos(a), 0)
    let back = V(cos(a) * cos(e), sin(a) * cos(e), sin(e))
    let up = simd_cross(back, right)
    let centre: V
    if orbit.label, let plate = robot.plate {
      centre = plate
    } else {
      centre = V(0.009, robot.aside, robot.centre)
    }
    shadow.opacity = CGFloat(min(1, max(0, e * 4)))

    // Fit both the mechanism and the brush reach before applying user zoom.
    let width = Double(robot.radius) * 2.85
    let height = Double(robot.radius) * (2.28 + 0.81 * abs(sin(orbit.elevation)))
    let visible = max(width / aspect, height)
    lens.simdTransform = simd_float4x4(columns: (
      SIMD4(right, 0), SIMD4(up, 0), SIMD4(back, 0), SIMD4(centre + back * 1.1, 1)))
    lens.camera?.fieldOfView = 360 / .pi * atan(visible / (2.2 * orbit.zoom))
  }
}
