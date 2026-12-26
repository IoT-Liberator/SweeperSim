// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

extension SessionChecks {
  /// No device, renderer or reference image. Exercise the same swept
  /// sections, coverage masks, materials and key handling as the live view.
  @MainActor static func checkBrushes(api: TraceLibrary, runtime: URL) throws {
    typealias P = SIMD3<Double>
    func near(_ a: P, _ b: P) { precondition(simd_distance(a, b) < 1e-8, "\(a) vs \(b)") }
    func pose(_ t: Double, _ x: Double, yaw: Double = 0) -> BrushTruth {
      let ticks = UInt64((t * 72_000_000).rounded())
      return BrushTruth(run: 1, sequence: ticks / 180_000 + 1, ticks: ticks, x: x, y: 0.4,
                     yaw: yaw, z: 0.01, floorZ: 0.25)
    }
    let records = RobotRecord.all
    let models = try records.map { try BrushModel(url: $0.description) }
    let expected: [String: (Double, Double, Double, [Double], Double, Double, Double)] = [
      "s50": (0, 0.168, 0.103, [-0.114], 0.075, 130, 330),
      "s6-pure": (0.015, 0.168, 0.095, [-0.105], 0.075, 130, 330),
      "mjstg1": (0.035, 0.16, 0.094, [0.108, -0.108], 0.072, 130, 280),
      "k10-plus": (-0.065, 0.125, 0.074, [-0.072], 0.062, 140, 310),
    ]
    let both = BrushDrive(main: true, side: true)
    for (i, model) in models.enumerated() {
      let id = records[i].directory
      let controls = BrushControls(try RobotCatalog.robot(records[i].name).geometry)
      precondition(controls.main == (model.main != nil))
      precondition(controls.side == model.sides.contains { $0.normalRPM != nil })
      guard let (dx, width, x, sideY, radius, normal, wall) = expected[id] else {
        preconditionFailure("Missing brush expectations for \(id)")
      }
      precondition(model.sides.count == sideY.count)
      for (j, hub) in model.sides.enumerated() {
        precondition(hub.position.x == x && hub.position.y == sideY[j])
        precondition(hub.radius == radius && hub.normalRPM == normal && hub.wallRPM == wall)
      }
      var path = BrushPath()
      var marks = [BrushPath.Mark]()
      func push(_ sample: BrushTruth, _ drive: BrushDrive = both) {
        path.append(sample, drive: drive, model: model) { marks.append($0) }
      }
      push(pose(0, 0.1))
      push(pose(0.1, 0.15))
      let bands = marks.compactMap { mark -> [P]? in
        if case .band(let a, let b, let c, let d) = mark { return [a, b, c, d] }
        return nil
      }
      near(bands.first![0], P(0.1 + dx, 0.4 - width / 2, 0.26))
      near(bands.last![2], P(0.15 + dx, 0.4 + width / 2, 0.26))
      marks.removeAll()
      push(pose(0.2, 0.15, yaw: .pi / 2))
      let turned = marks.compactMap { mark -> [P]? in
        if case .band(_, _, let c, let d) = mark { return [c, d] }
        return nil
      }
      precondition(turned.count >= 9)
      near(turned.last![0], P(0.15 - width / 2, 0.4 + dx, 0.26))
      near(turned.last![1], P(0.15 + width / 2, 0.4 + dx, 0.26))
      marks.removeAll()
      push(pose(0.3, 0.2), .off)
      push(pose(0.4, 0.3), .off)
      push(pose(0.5, 0.4))
      precondition(marks.isEmpty, "Joined across an off interval")
      push(pose(0.6, 0.45), BrushDrive(main: false, side: true))
      precondition(!marks.isEmpty && marks.allSatisfy { if case .stroke = $0 { return true }; return false })
      marks.removeAll()
      push(pose(0.7, 0.5), BrushDrive(main: true, side: false))
      push(pose(0.8, 0.55), BrushDrive(main: true, side: false))
      precondition(!marks.isEmpty && marks.allSatisfy { if case .band = $0 { return true }; return false })
      marks.removeAll()
      push(pose(0.8, 0.55))
      push(pose(2, 0.6))
      var reset = pose(2.1, 0.7)
      reset.run += 1
      push(reset)
      precondition(marks.isEmpty)
    }

    // Quarter of a revolution at 60 rpm plus a 90 degree turn, with the
    // chassis translating 100 mm. Compare every tip sample to the formula.
    let model = BrushModel(main: nil, sides: [.init(position: P(0.1, -0.12, 0.01),
                                                    radius: 0.075, normalRPM: 60, wallRPM: nil)])
    var path = BrushPath(), arc = [P]()
    path.append(pose(0, 0.1), drive: both, model: model) { _ in preconditionFailure() }
    path.append(pose(0.25, 0.2, yaw: .pi / 2), drive: both, model: model) { mark in
      guard case .stroke(let a, let b) = mark else { preconditionFailure() }
      if let last = arc.last { near(a, last) } else { arc.append(a) }
      arc.append(b)
    }
    precondition(arc.count == 19)
    for (k, tip) in arc.enumerated() {
      let t = Double(k) / 18, a = t * .pi / 2
      let x = 0.1 + 0.1 * t + 0.1 * cos(a) + 0.12 * sin(a) + 0.075 * cos(2 * a)
      let y = 0.4 + 0.1 * sin(a) - 0.12 * cos(a) + 0.075 * sin(2 * a)
      near(tip, P(x, y, 0.26))
    }
    var inclined = BrushPath()
    var start = pose(0, 0.1), end = pose(0.1, 0.15)
    start.roll = 0.1
    end.roll = start.roll
    let mainOnly = BrushDrive(main: true, side: false)
    inclined.append(start, drive: mainOnly, model: models[0]) { _ in preconditionFailure() }
    inclined.append(end, drive: mainOnly, model: models[0]) { mark in
      guard case .band(let a, let b, _, _) = mark else { preconditionFailure() }
      near(b - a, P(0, 0.168 * cos(0.1), 0.168 * sin(0.1)))
    }
    var driving = PhysicsV1(run: 1, ticks: 10_800_000)
    driving.rimL = 0.2
    let moving = inclined.brushTimes(at: driving)
    precondition(abs(moving.main - 0.15) < 1e-8 && moving.side == 0)
    inclined.interrupt()
    let stopped = inclined.brushTimes(at: driving)
    precondition(abs(stopped.main - 0.1) < 1e-8 && stopped.side == 0)
    let hubs = models.reduce(0) { $0 + $1.sides.count }
    print("BRUSH_GEOMETRY_OK \(models.count) models, \(hubs) hubs, widths and offsets, pivot, independent drives")

    let run = RobotRun()
    run.physics.attach(library: runtime)
    run.brushes.attach(run.physics.shared)
    func key(_ name: String) { run.brushes.request(BrushRequest(channel: "panel.key." + name)!) }
    precondition(!run.brushes.requested && BrushRequest(channel: "panel.key.cap") == nil)
    key("start")
    precondition(run.brushes.requested)
    key("start")
    precondition(!run.brushes.requested)
    key("spot")
    precondition(run.brushes.requested)
    key("dock")
    precondition(!run.brushes.requested)
    key("start")
    var wheels = PhysicsV1()
    precondition(BrushDrive.estimate(cleanRequested: true, wheels: wheels) == .off)
    wheels.rimL = -0.2
    wheels.rimR = 0.2
    precondition(BrushDrive.estimate(cleanRequested: false, wheels: wheels) == .off)
    precondition(BrushDrive.estimate(cleanRequested: true, wheels: wheels) == both)
    for i in 0...256 { run.brushes.samples.record(pose(Double(i) / 100, 0)) }
    let queue = run.brushes.samples.take()
    precondition(queue.gap && queue.frames.count == 1)
    run.brushes.samples.record(pose(0.1, 0.1))
    run.brushes.samples.record(pose(0.2, 0.2))
    let behind = PhysicsV1(run: 1, ticks: 7_200_000)
    precondition(run.brushes.samples.take(through: behind).frames.map(\.x) == [0.1])
    precondition(run.brushes.samples.take().frames.map(\.x) == [0.2])
    run.clear()
    precondition(!run.brushes.requested)
    print("BRUSH_REQUESTS_OK board acknowledgements, dock, stop, spot, rest, turn and queue gap")

    let layer = run.brushes, floor = layer.roller
    let a = P(0.25, 0.25, 0.35), b = P(0.25, 0.5, 0.35)
    let c = P(0.75, 0.5, 0.35), d = P(0.75, 0.25, 0.35)
    floor.band(a, b, c, d)
    let tile = floor.tiles[.zero]!
    precondition(tile.mask.filter { $0 == 1 }.count == 128 * 64)
    precondition(abs(tile.heights.max()! - 0.355) < 1e-6)
    floor.band(a, b, c, d)
    floor.band(a, b, c, d)
    precondition(tile.mask.filter { $0 == 2 }.count == 128 * 64 && tile.mask.max() == 2)
    layer.tips.stroke(a, d)
    let iso = BrushFloor.Look(dark: false, overhead: false)
    let top = BrushFloor.Look(dark: true, overhead: true)
    layer.display(iso, main: true, side: false)
    let geo = tile.node.geometry!
    precondition(geo.firstMaterial!.readsFromDepthBuffer && !geo.firstMaterial!.writesToDepthBuffer)
    precondition(!floor.root.isHidden && layer.tips.root.isHidden)
    layer.display(iso, main: false, side: true)
    precondition(floor.root.isHidden && !layer.tips.root.isHidden)
    layer.display(top, main: true, side: true)
    precondition(tile.node.geometry === geo && !geo.firstMaterial!.readsFromDepthBuffer)
    var worst = Double.infinity
    func luminance(_ colour: P) -> Double {
      func linear(_ v: Double) -> Double { v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4) }
      return 0.2126 * linear(colour.x) + 0.7152 * linear(colour.y) + 0.0722 * linear(colour.z)
    }
    for look in [iso, top] {
      let once = look.opacity(side: false, level: 1), twice = look.opacity(side: false, level: 2)
      precondition(0 < once && once < twice && twice < 1 && look.opacity(side: true, level: 255) < 1)
      let theme: SceneTheme = look.dark ? .night : .day
      for side in [true, false] {
        let pixel = look.colours(side: side)[side ? 255 : 1]
        let alpha = Double(pixel >> 24) / 255
        let paint = P(Double(pixel & 255), Double(pixel >> 8 & 255), Double(pixel >> 16 & 255)) / 255
        for room in theme.rooms + [theme.defaultRoom, theme.background] {
          let bg = P(Double(room >> 16), Double(room >> 8 & 255), Double(room & 255)) / 255
          let base = luminance(bg)
          // Both sRGB and linear-light compositing, after 8-bit rounding.
          for result in [luminance(bg * (1 - alpha) + paint),
                         base * (1 - alpha) + luminance(paint / alpha) * alpha] {
            worst = min(worst, (max(base, result) + 0.05) / (min(base, result) + 0.05))
          }
        }
      }
    }
    precondition(worst >= 3, "Lowest brush contrast \(worst)")
    print(String(format: "BRUSH_CONTRAST_OK %.2f minimum, both appearances, first pass and full stroke", worst))
    // A turn in place sweeps opposite wedges and leaves the other two empty.
    floor.clear()
    floor.band(P(0.5, 0.4, 0), P(0.5, 0.6, 0), P(0.4, 0.5, 0), P(0.6, 0.5, 0))
    let wedge = floor.tiles[.zero]!.mask
    precondition(wedge[134 * 256 + 122] == 1 && wedge[122 * 256 + 134] == 1)
    precondition(wedge[134 * 256 + 134] == 0 && wedge[122 * 256 + 122] == 0)
    floor.fit(SIMD2(1, 1), grid: Array(".#?.".utf8), columns: 2, cell: 0.5)
    floor.band(a, b, c, d)
    precondition(floor.tiles[.zero]!.mask.filter { $0 == 1 }.count == 64 * 64)
    floor.fit(SIMD2(32, 32))
    for j in 0..<16 {
      for i in 0..<16 {
        let shift = P(Double(i * 2), Double(j * 2), 0)
        floor.band(a + shift, b + shift, c + shift, d + shift)
      }
    }
    precondition(floor.tiles.count == 256 && floor.tiles[.zero]!.mask.max() == 1)
    precondition(floor.tiles[SIMD2(15, 15)]!.node.simdPosition == Vec(30, 30, 0))
    layer.clear()
    precondition(floor.tiles.isEmpty && layer.tips.tiles.isEmpty && floor.root.childNodes.isEmpty)
    print("BRUSH_FLOOR_OK 256 tiles per layer, raised floor, two-pass cap, wedges, depth, visibility and reset")
  }

  /// The floor's marks and the robot's map lie under the robot: they are drawn
  /// before its model, also from above, where they ignore the depth.
  @MainActor static func checkRobotOverFloor(runtime: URL) throws {
    let robot = sceneRobot(nil)
    let mesh = try RobotMesh.read(RobotRecord.all[0].description, library: runtime)
    SceneRobot.stand(mesh, in: robot.childNodes[0], lights: SCNNode(), dark: false)
    let brushes = BrushLayer()
    brushes.roller.band(SIMD3(0.25, 0.25, 0), SIMD3(0.25, 0.5, 0), SIMD3(0.75, 0.5, 0), SIMD3(0.75, 0.25, 0))
    brushes.tips.stroke(SIMD3(0.25, 0.25, 0), SIMD3(0.75, 0.25, 0))
    brushes.display(.init(dark: false, overhead: true), main: true, side: true)
    func drawn(_ root: SCNNode) -> [SCNNode] { root.childNodes { node, _ in node.geometry != nil } }
    let floor = (drawn(brushes.root) + RobotMapLayer().root.childNodes).map(\.renderingOrder)
    let over = drawn(robot).map(\.renderingOrder)
    precondition(floor.count > 2 && over.count > 1)
    precondition(floor.max()! < over.min()!, "the floor is drawn over the robot: \(floor.max()!) \(over.min()!)")
    precondition(SceneOrder.trail < SceneOrder.robot)
    precondition([SceneOrder.fan, SceneOrder.rayOld, SceneOrder.rayNear, SceneOrder.rayNewest, SceneOrder.ring,
                  SceneOrder.echo].allSatisfy { $0 > SceneOrder.robot })
    print("ROBOT_OVER_FLOOR_OK")
  }
}
