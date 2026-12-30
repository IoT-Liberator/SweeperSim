// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

extension SessionChecks {
  /// The live view's swept sections, coverage masks and materials, without
  /// a graphics device, renderer or reference image.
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
      "k10-plus": (-0.06, 0.125, 0.073, [-0.08], 0.062, 140, 310),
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
    let hubs = models.reduce(0) { $0 + $1.sides.count }
    print("BRUSH_GEOMETRY_OK \(models.count) models, \(hubs) hubs, widths and offsets, pivot, independent drives")

    var held = HeldPlaces()
    let places = [pose(0.1, 0.1), pose(0.2, 0.2)]
    precondition(places[0].ticks < places[1].ticks && places[0].run == 1)
    var reached = PhysicsV1(run: 1, ticks: places[0].ticks)
    precondition(held.take(places, through: reached).map(\.x) == [0.1])
    reached.ticks = places[1].ticks
    precondition(held.take([], through: reached).map(\.x) == [0.2] && held.take([], through: reached).isEmpty)
    precondition(held.take(places, through: PhysicsV1(run: 2, ticks: 0)).isEmpty, "another run's places")
    for i in 0...256 { precondition(held.take([pose(Double(i) / 100, 0)], through: nil).isEmpty) }
    precondition(held.take([], through: PhysicsV1(run: 1, ticks: .max)).count == 256)
    print("HELD_PLACES_OK held until the physics reaches them, the run's own, the newest without any")

    let run = RobotRun()
    let layer = run.brushes, floor = layer.roller
    let a = P(0.25, 0.25, 0.35), b = P(0.25, 0.5, 0.35)
    let c = P(0.75, 0.5, 0.35), d = P(0.75, 0.25, 0.35)
    let iso = BrushFloor.Look(dark: false, overhead: false)
    let top = BrushFloor.Look(dark: true, overhead: true)
    floor.band(a, b, c, d)
    layer.display(iso, main: true, side: false)
    // The drawn shape is the swept one, with sharp edges, however many the passes.
    var drawn = triangles(floor.root)
    precondition(abs(area(drawn) - 0.125) < 0.001, "covered \(area(drawn))")
    precondition(drawn.allSatisfy { t in t.allSatisfy { abs($0.z - 0.355) < 1e-6 } })
    floor.band(a, b, c, d)
    floor.band(P(0.4, 0.25, 0.35), P(0.4, 0.5, 0.35), P(0.6, 0.5, 0.35), P(0.6, 0.25, 0.35))
    layer.display(iso, main: true, side: false)
    drawn = triangles(floor.root)
    precondition(abs(area(drawn) - 0.125) < 0.001)
    for x in stride(from: 0.2503, to: 0.75, by: 0.0117) {
      for y in stride(from: 0.2501, to: 0.5, by: 0.0113) {
        precondition(covering(drawn, x, y) == 1, "a seam or an overlap at \(x) \(y)")
      }
    }
    // A slanted edge is a straight line, not steps of the nodes.
    floor.clear()
    let slope = 0.3
    func up(_ x: Double) -> Double { 0.2 + slope * (x - 0.1) }
    for i in 0..<100 {
      let x = 0.1 + Double(i) * 0.006
      floor.band(P(x, up(x), 0), P(x, up(x) + 0.125, 0), P(x + 0.006, up(x + 0.006) + 0.125, 0),
                 P(x + 0.006, up(x + 0.006), 0))
    }
    layer.display(iso, main: true, side: false)
    drawn = triangles(floor.root)
    for x in stride(from: 0.15, to: 0.65, by: 0.0071) {
      precondition(covering(drawn, x, up(x) - 0.0008) == 0 && covering(drawn, x, up(x) + 0.0008) == 1,
                   "the edge is off at \(x)")
      precondition(covering(drawn, x, up(x) + 0.0625) == 1)
    }
    layer.tips.stroke(a, d, tick: 1)
    layer.display(iso, main: true, side: false)
    let material = floor.root.childNodes[0].geometry!.firstMaterial!
    precondition(material.readsFromDepthBuffer && !material.writesToDepthBuffer && material.transparency < 1)
    precondition(!floor.root.isHidden && layer.tips.root.isHidden)
    layer.display(iso, main: false, side: true)
    precondition(floor.root.isHidden && !layer.tips.root.isHidden)
    layer.display(top, main: true, side: true)
    precondition(floor.root.childNodes[0].geometry!.firstMaterial === material && !material.readsFromDepthBuffer)
    // An arc has one width on the floor.
    precondition(abs(area(triangles(layer.tips.root)) - 0.5 * BrushFloor.lineWidth) < 1e-6)
    // Gone over again, it is not drawn again.
    layer.tips.stroke(a, d, tick: 72_000_000)
    layer.display(top, main: true, side: true)
    precondition(triangles(layer.tips.root).count == 2)
    var worst = Double.infinity
    func luminance(_ colour: P) -> Double {
      func linear(_ v: Double) -> Double { v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4) }
      return 0.2126 * linear(colour.x) + 0.7152 * linear(colour.y) + 0.0722 * linear(colour.z)
    }
    for look in [iso, top] {
      let theme: SceneTheme = look.dark ? .night : .day
      // Of the main brush's band more than half is floor.
      precondition((0.2..<0.5).contains(look.opacity(side: false)))
      let alpha = look.opacity(side: true)
      precondition(0 < alpha && alpha < 1)
      let paint = P(look.colour(side: true)) * alpha
      for room in theme.rooms + [theme.defaultRoom, theme.background] {
        let bg = P(Double(room >> 16), Double(room >> 8 & 255), Double(room & 255)) / 255
        let base = luminance(bg)
        // Both sRGB and linear-light compositing.
        for result in [luminance(bg * (1 - alpha) + paint),
                       base * (1 - alpha) + luminance(paint / alpha) * alpha] {
          worst = min(worst, (max(base, result) + 0.05) / (min(base, result) + 0.05))
        }
      }
    }
    precondition(worst >= 3, "Lowest brush contrast \(worst)")
    print(String(format: "BRUSH_CONTRAST_OK %.2f minimum, both appearances", worst))
    // A turn in place sweeps opposite wedges and leaves the other two empty.
    floor.clear()
    floor.band(P(0.5, 0.4, 0), P(0.5, 0.6, 0), P(0.4, 0.5, 0), P(0.6, 0.5, 0))
    layer.display(top, main: true, side: true)
    drawn = triangles(floor.root)
    precondition(covering(drawn, 0.47, 0.56) == 1 && covering(drawn, 0.53, 0.44) == 1)
    precondition(covering(drawn, 0.53, 0.56) == 0 && covering(drawn, 0.47, 0.44) == 0)
    floor.fit(grid: Array(".#?.".utf8), columns: 2, cell: 0.5)
    floor.band(a, b, c, d)
    layer.display(top, main: true, side: true)
    precondition(abs(area(triangles(floor.root)) - 0.0625) < 0.004, "\(area(triangles(floor.root)))")
    // The first mark stays however far the run goes, and the two squares of a
    // border agree on it.
    floor.fit()
    for j in 0..<16 {
      for i in 0..<16 {
        let shift = P(Double(i * 2), Double(j * 2), 0)
        floor.band(a + shift, b + shift, c + shift, d + shift)
      }
    }
    layer.display(top, main: true, side: true)
    precondition(abs(area(triangles(floor.root)) - 256 * 0.125) < 0.3)
    layer.clear()
    precondition(floor.tiles.isEmpty && floor.root.childNodes.isEmpty && layer.tips.root.childNodes.isEmpty)
    print("BRUSH_FLOOR_OK union without seams or overlap, straight edges, raised floor, arcs, depth and reset")
  }

  /// The triangles drawn under `root`, in scene metres.
  @MainActor private static func triangles(_ root: SCNNode) -> [[SIMD3<Double>]] {
    root.childNodes.flatMap { node -> [[SIMD3<Double>]] in
      guard let geometry = node.geometry, let source = geometry.sources(for: .vertex).first,
            let element = geometry.elements.first else { return [] }
      let at = source.data.withUnsafeBytes { bytes in
        (0..<source.vectorCount).map { i -> SIMD3<Double> in
          let start = source.dataOffset + i * source.dataStride
          func read(_ k: Int) -> Double {
            let offset = start + k * source.bytesPerComponent
            return source.bytesPerComponent == 8 ? bytes.loadUnaligned(fromByteOffset: offset, as: Double.self)
              : Double(bytes.loadUnaligned(fromByteOffset: offset, as: Float.self))
          }
          return SIMD3(read(0), read(1), read(2)) + SIMD3<Double>(node.simdPosition)
        }
      }
      let index = element.data.withUnsafeBytes { bytes in
        (0..<element.primitiveCount * 3).map {
          Int(bytes.loadUnaligned(fromByteOffset: $0 * element.bytesPerIndex, as: UInt32.self))
        }
      }
      return stride(from: 0, to: index.count, by: 3).map { [at[index[$0]], at[index[$0 + 1]], at[index[$0 + 2]]] }
    }
  }

  private static func cross(_ a: SIMD3<Double>, _ b: SIMD3<Double>, _ x: Double, _ y: Double) -> Double {
    (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x)
  }

  private static func area(_ triangles: [[SIMD3<Double>]]) -> Double {
    triangles.reduce(0) { $0 + abs(cross($1[0], $1[1], $1[2].x, $1[2].y)) / 2 }
  }

  /// How many triangles lie over the point.
  private static func covering(_ triangles: [[SIMD3<Double>]], _ x: Double, _ y: Double) -> Int {
    triangles.filter { t in
      let sides = (0..<3).map { cross(t[$0], t[($0 + 1) % 3], x, y) }
      return sides.allSatisfy { $0 > 0 } || sides.allSatisfy { $0 < 0 }
    }.count
  }

  /// The floor's marks and the robot's map lie under the robot: they are drawn
  /// before its model, also from above, where they ignore the depth.
  @MainActor static func checkRobotOverFloor(runtime: URL) throws {
    let robot = sceneRobot(nil)
    let mesh = try RobotMesh.read(RobotRecord.all[0].description, library: runtime)
    try SceneRobot.stand(mesh, in: robot.childNodes[0], dark: false, library: runtime)
    let brushes = BrushLayer()
    brushes.roller.band(SIMD3(0.25, 0.25, 0), SIMD3(0.25, 0.5, 0), SIMD3(0.75, 0.5, 0), SIMD3(0.75, 0.25, 0))
    brushes.tips.stroke(SIMD3(0.25, 0.25, 0), SIMD3(0.3, 0.25, 0), tick: 1)
    brushes.display(.init(dark: false, overhead: true), main: true, side: true)
    func drawn(_ root: SCNNode) -> [SCNNode] { root.childNodes { node, _ in node.geometry != nil } }
    let floor = (drawn(brushes.root) + RobotMapLayer().root.childNodes).map(\.renderingOrder)
    let over = drawn(robot).map(\.renderingOrder)
    precondition(floor.count > 2 && over.count > 1)
    precondition(floor.max()! < over.min()!, "the floor is drawn over the robot: \(floor.max()!) \(over.min()!)")
    precondition(SceneOrder.trail < SceneOrder.robot && SceneOrder.cloud < SceneOrder.robot)
    precondition([SceneOrder.fan, SceneOrder.rayOld, SceneOrder.rayNear, SceneOrder.rayNewest, SceneOrder.ring,
                  SceneOrder.echo].allSatisfy { $0 > SceneOrder.robot })
    print("ROBOT_OVER_FLOOR_OK")
  }
}
