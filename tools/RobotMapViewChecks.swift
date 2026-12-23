// SPDX-License-Identifier: Apache-2.0
import SceneKit
import SwiftUI
import simd

extension SessionChecks {
  /// Inspect the geometry installed on the actual nodes. No view or GPU.
  @MainActor static func checkMapLayer() {
    typealias V = SIMD3<Double>
    func near(_ a: V, _ b: V) {
      precondition(simd_distance(a, b) < 1e-6, "\(a) != \(b)")
    }
    func vertices(_ node: SCNNode) -> [V] {
      let source = node.geometry!.sources(for: .vertex)[0]
      return source.data.withUnsafeBytes { bytes in
        (0..<source.vectorCount).map { i in
          let offset = source.dataOffset + i * source.dataStride
          func value(_ j: Int) -> Double {
            Double(bytes.loadUnaligned(fromByteOffset: offset + 4 * j, as: Float.self))
          }
          return V(value(0), value(1), value(2))
        }
      }
    }

    var map = RobotMapModel()
    map.grid = RobotMapGrid(
      t: 10, x: 510, y: 513, width: 3, height: 2, cells: [0, 1, 2, 1, 2, 3], walls: 2, free: 2)
    map.path = [SIMD2(0, 0), SIMD2(1000, -500)]
    map.pose = RobotMapPose(t: 10, valid: true, x: 1000, y: -500, yaw: -.pi / 2, pathCount: 2)
    let layer = RobotMapLayer()
    let day = RobotMapPalette(.light).believed, night = RobotMapPalette(.dark).believed
    let top = LidarDepth(height: 0.088, toCamera: V(0, 0, 1), overhead: true)
    layer.update(.init(model: map, revision: 1), depth: top, colour: day)
    precondition(layer.root.isHidden && layer.walls.geometry == nil)
    map.fit = RobotMapFit(rotation: .pi / 2, translation: SIMD2(3, 1), rms: 0, peak: 0, pairs: 7)
    let input = RobotMapLayer.Input(model: map, revision: 2)
    layer.update(input, depth: top, colour: day)
    let nodes = [layer.walls, layer.other, layer.path, layer.pose]
    let geometries = nodes.map { $0.geometry! }
    precondition(!layer.root.isHidden && geometries.allSatisfy { !$0.firstMaterial!.readsFromDepthBuffer })
    let walls = vertices(layer.walls), other = vertices(layer.other)
    precondition(walls.count == 8 && other.count == 4)
    // Cropped cells (1,0) and (0,1), and the one faint 'other' cell.
    let first = V(2.925, 0.975, 0)
    near((walls[0] + walls[2]) / 2, first)
    near((walls[4] + walls[6]) / 2, V(2.875, 0.925, 0))
    near((other[0] + other[2]) / 2, V(2.875, 1.025, 0))
    let path = vertices(layer.path)
    near((path[0] + path[1]) / 2, V(3, 1, 0))
    near((path[2] + path[3]) / 2, V(3.5, 2, 0))
    near(vertices(layer.pose)[0], V(3.66, 2, 0))  // heading +X after registration

    for x in [-1.0, 1.0] {
      for y in [-1.0, 1.0] {
        let back = simd_normalize(V(x, y, 1))
        let depth = LidarDepth(height: 0.117, toCamera: back, overhead: false)
        layer.update(input, depth: depth, colour: night)
        near(V(layer.root.simdPosition), V(0, 0, depth.height))
        for (i, node) in nodes.enumerated() {
          precondition(node.geometry === geometries[i])
          let material = node.geometry!.firstMaterial!
          precondition(material.readsFromDepthBuffer && !material.writesToDepthBuffer)
          let radius = node === layer.pose ? 0.1 : RobotMapLayer.radius
          let bias = node === layer.path ? LidarDepth.lineBias : LidarDepth.pointBias(radius: radius)
          near(V(node.simdPosition), back * bias)
          precondition(bias <= 0.05)
        }
        // Every corner clears a visible face, but cannot emerge through a
        // 5 cm thick wall in front of this cell.
        for point in walls.prefix(4) {
          let delta = point - first + V(layer.walls.simdPosition)
          precondition(delta.x * x > 0 && delta.y * y > 0)
          precondition(abs(delta.x) < 0.05 && abs(delta.y) < 0.05)
        }
      }
    }
    layer.update(nil, depth: top, colour: day)
    precondition(layer.root.isHidden)
    layer.update(input, depth: top, colour: day)
    precondition(layer.walls.geometry === geometries[0] && !layer.root.isHidden)
    precondition(nodes.allSatisfy { !$0.geometry!.firstMaterial!.readsFromDepthBuffer })
    map.pose?.valid = false
    map.path = [SIMD2(0, 0), SIMD2(1000, 0)]
    layer.update(.init(model: map, revision: 3), depth: top, colour: day)
    precondition(layer.pose.geometry == nil && layer.path.geometry !== geometries[2])
    near((vertices(layer.path)[2] + vertices(layer.path)[3]) / 2, V(3, 2, 0))
    print("MAP_LAYER_OK registered walls, other, path, pose, four views, depth, flat top, geometry reuse")
  }

  /// A synthetic division into two rooms, through the shared view, into the
  /// model, the pictures and the map layer.
  @MainActor static func checkRooms(runtime: URL?) throws {
    func base64(_ bytes: [UInt8]) -> String { Data(bytes).base64EncodedString() }
    // A 6 x 2 box of floor: three cells of room 1, then three of room 2.
    let grid = "ROBOT_MAP_GRID t=1.000 x=500 y=600 w=6 h=2 cell_mm=50 size=1024 walls=0 free=12 rle=\(base64([2 << 6 | 11]))"
    let rooms = "ROBOT_MAP_ROOMS t=2.000 x=500 y=600 w=6 h=2 cell_mm=50 size=1024 rooms=2 cells=12 rle=\(base64([1, 2, 2, 2, 1, 2, 2, 2]))"
    var map = RobotMapModel()
    if let runtime {
      guard let view = NativeView(library: runtime, packaged: runtime) else { preconditionFailure("no view") }
      func take(_ line: String) {
        precondition(map.receive([.map(line, 2, grid: false, pose: false, status: false, pathCount: nil, reason: nil)], from: view), line)
      }
      take(grid)
      precondition(map.grid != nil && map.rooms == nil)
      take(rooms)
      precondition(map.rooms?.labels.map(\.id) == [1, 2] && map.roomsRevision == 1, "\(String(describing: map.rooms))")
      precondition(map.rooms?.room(column: 500, row: 600) == 1 && map.rooms?.room(column: 505, row: 601) == 2)
      precondition(map.rooms?.room(column: 499, row: 600) == 0)
      for label in map.rooms!.labels {
        precondition(map.rooms!.room(column: 500 + label.column, row: 600 + label.row) == label.id)
      }
      take("ROBOT_MAP_ROOMS t=3.000 rooms=0")
      precondition(map.rooms == nil && map.roomsRevision == 2 && map.grid != nil)
      take(rooms)
      precondition(map.rooms?.labels.count == 2)
    } else {
      map.grid = RobotMapGrid(t: 1, x: 500, y: 600, width: 6, height: 2, cells: Array(repeating: 2, count: 12), walls: 0, free: 12)
      map.rooms = RobotMapRooms(
        x: 500, y: 600, width: 6, height: 2, cells: [1, 1, 1, 2, 2, 2, 1, 1, 1, 2, 2, 2],
        labels: [.init(id: 1, column: 1, row: 0, cells: 6), .init(id: 2, column: 4, row: 0, cells: 6)])
      map.roomsRevision = 1
    }
    map.status = .ok
    precondition(RobotMapText.line(map, running: true).contains("2 rooms"), RobotMapText.line(map, running: true))
    for scheme in [ColorScheme.light, .dark] {
      let palette = RobotMapPalette(scheme)
      let image = RobotMapPictures.shared.map(map, style: .own, palette: palette)!
      let data = image.dataProvider!.data! as Data
      func pixel(_ column: Int) -> Int { Int(data[4 * column]) << 16 | Int(data[4 * column + 1]) << 8 | Int(data[4 * column + 2]) }
      precondition(pixel(0) == RobotRoomTint.colour(1, dark: palette.dark) && pixel(5) == RobotRoomTint.colour(2, dark: palette.dark))
      precondition(pixel(0) != pixel(5))
    }
    map.fit = RobotMapFit(rotation: 0, translation: SIMD2(0, 0), rms: 0, peak: 0, pairs: 7)
    let layer = RobotMapLayer()
    let top = LidarDepth(height: 0.088, toCamera: SIMD3(0, 0, 1), overhead: true)
    layer.update(.init(model: map, revision: 1), depth: top, colour: RobotMapPalette(.light).believed)
    // Two rows of one run per room: two quads in each of two tints.
    let counts = layer.tints.map { $0.geometry.map { $0.sources(for: .vertex)[0].vectorCount } ?? 0 }
    precondition(counts[0] == 8 && counts[1] == 8 && counts[2...].allSatisfy { $0 == 0 }, "\(counts)")
    precondition(layer.tints[0].geometry?.firstMaterial != nil)
    map.rooms = nil
    layer.update(.init(model: map, revision: 2), depth: top, colour: RobotMapPalette(.light).believed)
    precondition(layer.tints.allSatisfy { $0.geometry == nil })
    print("MAP_ROOMS_OK \(runtime == nil ? "model" : "shared view and model"), pictures in both appearances, layer")
  }

  /// Which views make the MCU's transfers be recorded, and how the spans
  /// without are kept.
  static func checkTraceDemand() {
    func wanted(_ focus: Bool, _ simulation: Bool, _ shown: Bool, _ physics: Bool) -> Bool {
      TraceGaps.wanted(focusScreen: focus, simulationScreen: simulation, analyzerShown: shown, physicsTab: physics)
    }
    precondition(wanted(true, false, false, false), "MCU Focus draws the counts")
    precondition(wanted(false, true, true, false), "the analyzer or bytes tab on screen")
    precondition(!wanted(false, true, true, true), "the Physics tab needs no transfers")
    precondition(!wanted(false, true, false, false), "a console tab of the narrow dock")
    precondition(!wanted(false, false, true, false), "Mechanics covers the dock")
    var spans = TraceGaps()
    spans.start(at: 5)
    precondition(spans.isEmpty)
    spans.stop(at: 0)
    spans.stop(at: 3)
    precondition(spans.gaps == [.init(from: 0, to: nil)] && spans.interrupts(1, 2))
    spans.start(at: 10)
    spans.stop(at: 20)
    spans.start(at: 30)
    precondition(spans.gaps == [.init(from: 0, to: 10), .init(from: 20, to: 30)])
    precondition(spans.interrupts(15, 25) && !spans.interrupts(11, 19) && !spans.interrupts(31, 40))
    precondition(spans.begun(from: 0, before: 25).map(\.from) == [20, 0])
    print("TRACE_DEMAND_OK views, gaps")
  }

  static func checkMiddleMap() {
    let box = CGRect(x: -2000, y: 1300, width: 1200, height: 800)
    let size = CGSize(width: 350, height: 250)
    let before = RobotMapDrawing.middle(box, in: size, scale: 0.1, fit: nil)
    precondition(before == RobotMapDrawing.fitting(box, in: size, scale: 0.1))
    precondition(RobotMapText.orientation(nil).contains("original orientation"))
    let centre = CGPoint(x: box.midX, y: box.midY)
    let p = CGPoint(x: box.midX + 200, y: box.midY + 100)
    for (angle, x, y) in [(Double.pi, 155.0, 135.0), (.pi / 2, 165, 105), (-.pi / 2, 185, 145)] {
      var fit = RobotMapFit(rotation: angle, translation: SIMD2(8, 3), rms: 0, peak: 0, pairs: 6)
      let turn = RobotMapDrawing.middle(box, in: size, scale: 0.1, fit: fit)
      let c = centre.applying(turn), q = p.applying(turn)
      precondition(hypot(c.x - 175, c.y - 125) < 1e-9 && hypot(q.x - x, q.y - y) < 1e-9)
      fit.translation = SIMD2(-10, -5)
      precondition(RobotMapDrawing.middle(box, in: size, scale: 0.1, fit: fit) == turn)
      precondition(RobotMapText.orientation(fit).contains(String(format: "%.1f°", angle * 180 / .pi)))
    }
    print("MIDDLE_MAP_OK centred, unchanged before fit, 180 and ±90 degrees, no fitted translation")
  }

  static func checkComparisonScan(runtime: URL) async throws {
    let mesh = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    defer { try? FileManager.default.removeItem(at: mesh) }
    let robots = URL(fileURLWithPath: "robots", isDirectory: true)
    let sdf = ComparisonScan.modelURL(arguments: [], environment: nil, robots: robots)!
    let height = try ComparisonScan.scannerHeight(in: sdf)
    precondition(height == 0.088)
    let data = """
      mesh1 2 1 0.05 .#
      2
      0 0 0  0.1 0 0  0.1 0.05 0
      0 0 0  0 0.05 0  0.1 0.05 0
      2
      0.02 0 0  0.02 0.05 0  0.02 0 0.3
      0.07 0 0  0.07 0.05 0  0.07 0 0.056
      0
      """
    try Data(data.utf8).write(to: mesh)
    func plan() -> FloorPlan {
      FloorPlan(
        source: mesh, name: "Synthetic", width: 2, height: 1, cell: 0.05, grid: ".#", start: [0, 0, 0],
        drop: nil, wall: nil, stairs: nil, segments: [], dock: nil, dockApproach: nil,
        mesh: mesh, viewFile: nil, meshView: nil, meshViewProblem: nil)
    }
    let house = plan()
    let first = try await house.comparison.load(plan: house, model: sdf, library: runtime)
    precondition(first.cells == [RobotMapGrid.wall, RobotMapGrid.free])
    let restored = try await house.comparison.load(plan: house, model: sdf, library: runtime)
    precondition(restored.scannerHeight == height && restored.cells == first.cells)
    try Data(data.replacingOccurrences(of: "0.02", with: "0.08").utf8).write(to: mesh)
    let again = try await house.comparison.load(plan: house, model: sdf, library: runtime)
    let reload = plan()
    let second = try await reload.comparison.load(plan: reload, model: sdf, library: runtime)
    precondition(again.cells == first.cells && second.cells == [RobotMapGrid.free, RobotMapGrid.wall])
    precondition(house.comparison.id != reload.comparison.id)
    print("COMPARISON_SCAN_OK S50 88 mm, mesh replaces grid, one cut per loaded scene, reload")
  }
}
