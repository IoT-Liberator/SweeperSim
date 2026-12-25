// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

enum MechanicsSubject { case robot, pair, dock }

private let dockYaw = Double.pi - 1.42

struct OrbitCamera: Equatable {
  var yaw = -0.83, elevation = 0.59, zoom = 1.0
  var label = false

  static func overhead(_ subject: MechanicsSubject, underside: Bool) -> OrbitCamera {
    // The two labels face opposite ways in their respective local frames.
    let yaw = subject == .dock ? dockYaw - .pi : (underside ? 0 : -.pi)
    return OrbitCamera(yaw: yaw, elevation: underside ? -.pi / 2 : .pi / 2)
  }

  mutating func orbit(_ horizontal: Double, _ vertical: Double) {
    yaw += horizontal
    elevation = min(.pi / 2, max(-.pi / 2, elevation + vertical))
  }

  mutating func scale(_ factor: Double) { zoom = min(6, max(0.5, zoom * factor)) }
}

/// What the stage shows.
@MainActor struct StagedRobot {
  let root: SCNNode
  let station: SCNNode?
  /// Metres.
  let radius, centre, aside: Float
  let backdrop: [[Float]]?
  let plate: SIMD3<Float>?
}

extension MechanicsRig {
  var staged: StagedRobot {
    StagedRobot(root: root, station: station, radius: radius, centre: centre, aside: aside,
      backdrop: backdrop, plate: plate)
  }
}

/// The dock is displayed beside the robot for inspection. Keep it outside
/// the physics hierarchy: it must neither tilt with the chassis nor imply
/// that the robot is seated or charging.
@MainActor final class MechanicsStage {
  private typealias V = SIMD3<Float>
  let scene = SCNScene()
  let lens = SCNNode()
  private let robot: StagedRobot
  private let robotStand = SCNNode(), dockStand = SCNNode()
  private let robotShadow = SCNNode(), dockShadow = SCNNode()

  init(robot: StagedRobot, dark: Bool) {
    self.robot = robot
    let world = scene.rootNode
    world.addChildNode(robotStand)
    robotStand.addChildNode(robot.root)
    robotStand.addChildNode(robotShadow)
    dockStand.name = "dock_stand"
    world.addChildNode(dockStand)
    if let station = robot.station {
      dockStand.addChildNode(station)
      dockStand.addChildNode(dockShadow)
    }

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
    // Feathered contact shadows on a transparent ground plane. The orbit
    // removes them at grazing angles so they can never hide the mechanism.
    func shadow(_ parent: SCNNode, _ width: CGFloat, _ height: CGFloat, _ falloff: [CGFloat], _ x: Float = 0) {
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
      let shape = SCNPlane(width: width, height: height)
      shape.firstMaterial = mat
      let plane = SCNNode(geometry: shape)
      plane.castsShadow = false
      plane.renderingOrder = -1
      plane.simdPosition = V(x, 0, -0.001)
      parent.addChildNode(plane)
    }
    let diameter = CGFloat(robot.radius) * 2
    shadow(robotShadow, diameter * 1.44, diameter * 1.44, [0.95, 0.85, 0.80, 0.79, 0.55, 0.12, 0.05, 0])
    shadow(dockShadow, 0.265, 0.283, [0.92, 0.9, 0.47, 0.07, 0])
    shadow(dockShadow, 0.133, 0.238, [0.94, 0.88, 0.72, 0.17, 0], 0.034)
  }

  private static func rgb(_ colour: [Float]) -> Int {
    colour.reduce(0) { $0 << 8 | Int(($1 * 255).rounded()) }
  }

  func frame(_ orbit: OrbitCamera, _ subject: MechanicsSubject, aspect: Double) {
    let a = Float(orbit.yaw), e = Float(orbit.elevation)
    let right = V(-sin(a), cos(a), 0)
    let back = V(cos(a) * cos(e), sin(a) * cos(e), sin(e))
    let up = simd_cross(back, right)
    let horizontal = V(cos(a), sin(a), 0)
    let centre: V
    if orbit.label, let plate = robot.plate {
      centre = plate
    } else if subject == .dock {
      centre = V(0, 0, 0.048)
    } else {
      centre = V(0.009, robot.aside, robot.centre)
    }
    lens.simdTransform = simd_float4x4(columns: (
      SIMD4(right, 0), SIMD4(up, 0), SIMD4(back, 0), SIMD4(centre + back * 1.1, 1)))
    robotStand.isHidden = subject == .dock
    dockStand.isHidden = subject == .robot
    robotStand.simdPosition = subject == .pair ? -right * 0.106 : .zero
    dockStand.simdPosition = subject == .pair ? right * 0.196 - horizontal * 0.088 : .zero
    dockStand.simdEulerAngles.z = Float(dockYaw)
    let strength = CGFloat(min(1, max(0, e * 4)))
    robotShadow.opacity = strength
    dockShadow.opacity = strength

    // Fit both the mechanism and the brush reach before applying user zoom.
    let width: Double, height: Double
    let tilt = abs(sin(orbit.elevation))
    switch subject {
    case .pair:
      width = 0.71
      height = 0.41 + Double(robot.radius) * 0.81 * tilt
    case .robot:
      width = Double(robot.radius) * 2.85
      height = Double(robot.radius) * (2.28 + 0.81 * tilt)
    case .dock:
      width = 0.29
      height = 0.19 + 0.06 * tilt
    }
    let visible = max(width / aspect, height)
    lens.camera?.fieldOfView = 360 / .pi * atan(visible / (2.2 * orbit.zoom))
  }
}
