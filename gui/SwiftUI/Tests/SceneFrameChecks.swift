// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
import SceneKit
import simd

extension SessionChecks {
  /// The scene's view draws whole frames, as when the app opens: from above
  /// and obliquely, over a grid and over a meshed scene, with every kind of
  /// ray, one of them mirrored by glass.
  @MainActor static func checkSceneFrames(runtime: URL) throws {
    let projection = ScanProjection(runtime)
    let packaged = try SceneFile.read(from: URL(fileURLWithPath: "scenes/bathroom/bathroom.json"), runtime: runtime)
    precondition(packaged.hasDisplay)
    let grid = madeUpScene()
    let history = ScanHistory(api: projection)
    history.setBeams((0..<360).map { bin in
      let angle = Double(bin) * .pi / 180
      let x = 1 + 0.8 * cos(angle), y = 1 + 0.8 * sin(angle)
      return Beam(
        tick: UInt64(bin + 1), bin: bin, ox: 1, oy: 1, x: x, y: y, distance: 0.8,
        mirrored: bin == 100 ? [SIMD3(1, 1.5, 0), SIMD3(0.6, 1.2, 0)] : [])
    })
    history.setTrail([CGPoint(x: 0.5, y: 0.5), CGPoint(x: 1, y: 1)])
    precondition(history.beams.contains { !$0.mirrored.isEmpty })
    var frames = 0
    for first in [grid, packaged] {
      let renderer = SceneRenderer(sceneFile: first, theme: .day, geometry: nil, robot: nil)
      defer { renderer.show(onScreen: false) }
      for scene in [first, first.hasDisplay ? grid : packaged] {
        for (theme, overhead) in [(SceneTheme.day, true), (.night, false), (.day, false)] {
          let camera = SceneProjection(
            sceneFile: scene, size: CGSize(width: 800, height: 600), pose: [1, 1, 0], quarter: 0, overhead: overhead,
            zoom: 1, pan: .zero, follow: false)
          let view = SceneViewport(
            sceneFile: scene, camera: camera, pose: [1, 1, 0], history: history, emitted: 360,
            showRays: true, showHits: true, showTrail: true, changedParts: [:])
          renderer.show(scene)
          renderer.apply(theme: theme, in: view)
          renderer.drawFrame(view)
          // The echoes and, apart from them, the mirrored one.
          let echoes = renderer.scene!.rootNode.childNodes.filter {
            $0.renderingOrder == SceneOrder.echo && $0.geometry != nil
          }
          precondition(echoes.count == 2, "The mirrored echo is not drawn apart: \(echoes.count)")
          let lights = renderer.scene!.rootNode.childNodes { node, _ in node.light != nil }.compactMap(\.light)
          precondition(lights.filter { $0.type == .ambient }.count == 1, "The scene is lit twice")
          precondition(lights.reduce(0) { $0 + $1.intensity } <= 1100)
          frames += 1
        }
      }
    }
    print("SCENE_FRAMES_OK \(frames) frames, grid and meshed scenes, both appearances, a mirrored ray")
  }

  /// A tilted robot's rays, the fan, the echoes, the mirrored path and the
  /// live beam go where the light went, not level at the lens's height.
  @MainActor static func checkTiltedRays(runtime: URL) throws {
    let history = ScanHistory(api: ScanProjection(runtime))
    // Ahead the lens looks down and the rays end on the floor.
    history.setBeams((0..<9).map { bin in
      Beam(tick: UInt64(bin + 1), bin: bin, ox: 1, oy: 1, oz: 0.1, x: 1.8, y: 1 + Double(bin) * 0.02, z: 0,
           distance: 0.806, mirrored: bin == 4 ? [SIMD3(1.8, 1.08, 0.05), SIMD3(1.5, 1.4, 0.05)] : [])
    })
    let scene = madeUpScene()
    let renderer = SceneRenderer(sceneFile: scene, theme: .day, geometry: nil, robot: nil)
    renderer.frame = NSRect(x: 0, y: 0, width: 800, height: 600)
    defer { renderer.show(onScreen: false) }
    let snapshots = ToldPlace(), source = PoseSource()
    source.attach(snapshots)
    // Nose down by 0.07 rad, the head ahead.
    snapshots.truth = (BrushTruth(run: 1, sequence: 1, ticks: 1, x: 1, y: 1, pitch: 0.07, scannerX: 1, scannerY: 1,
                                     scannerZ: 0.1, flags: 1, bins: 9))
    let camera = SceneProjection(
      sceneFile: scene, size: CGSize(width: 800, height: 600), pose: [1, 1, 0], quarter: 0, overhead: false,
      zoom: 1, pan: .zero, follow: false)
    renderer.drawFrame(SceneViewport(
      sceneFile: scene, camera: camera, pose: [1, 1, 0], history: history, emitted: 9,
      showRays: true, showHits: true, showTrail: false, source: source, changedParts: [:]))
    _ = renderer.snapshot()
    func heights(_ order: Int) -> (low: Float, high: Float) {
      var z = [Float]()
      renderer.scene!.rootNode.enumerateHierarchy { node, _ in
        if node.renderingOrder == order, let geometry = node.geometry { z += vertices(geometry).map(\.z) }
      }
      precondition(!z.isEmpty, "nothing drawn at order \(order)")
      return (z.min()!, z.max()!)
    }
    for (name, order) in [("rays", SceneOrder.rayNear), ("fan", SceneOrder.fan)] {
      let z = heights(order)
      precondition(z.low < 0.03 && z.high > 0.06, "\(name) from \(z.low) to \(z.high)")
    }
    // Echoes on the floor, the mirrored one above it.
    precondition(heights(SceneOrder.echo).high < 0.08, "echoes at \(heights(SceneOrder.echo))")
    // The live beam: 0.8 m down the robot's plane from the lens.
    let beam = heights(SceneOrder.rayNewest)
    precondition(beam.high - beam.low > 0.035 && beam.high - beam.low < 0.06, "beam \(beam)")
    print("SCENE_TILTED_OK rays, fan, echoes and the live beam at their own heights")
  }

  static func vertices(_ geometry: SCNGeometry) -> [SIMD3<Float>] {
    let source = geometry.sources(for: .vertex)[0]
    return source.data.withUnsafeBytes { bytes in
      (0..<source.vectorCount).map {
        let at = source.dataOffset + $0 * source.dataStride
        return SIMD3(
          bytes.loadUnaligned(fromByteOffset: at, as: Float.self),
          bytes.loadUnaligned(fromByteOffset: at + 4, as: Float.self),
          bytes.loadUnaligned(fromByteOffset: at + 8, as: Float.self))
      }
    }
  }

  /// A room of 2 m by 2 m without a wall.
  static func madeUpScene(
    _ grid: String = String(repeating: ".", count: 1600), dock: [Double]? = nil
  ) -> SceneFile {
    SceneFile(
      source: URL(fileURLWithPath: dock == nil ? "synthetic" : "docked"), name: "Synthetic", width: 40, height: 40,
      cell: 0.05, grid: grid, start: [1, 1, 0],
      drop: nil, wall: nil, stairs: nil, segments: [], dock: dock, dockApproach: nil,
      mesh: nil, viewFile: nil, meshView: nil, meshViewProblem: nil)
  }

  /// The robot in the house is posed from the run: its brushes turn between two
  /// physics samples, never by more than the eye can follow, hold while the run
  /// stands still, and the model is neutral again once the run is cleared.
  @MainActor static func checkSceneRobot(runtime: URL) async throws {
    let record = RobotRecord.all.first { $0.directory == "k10-plus" }!
    let mesh = try RobotMesh.read(record.description, library: runtime)
    let grid = madeUpScene()
    let renderer = SceneRenderer(sceneFile: grid, theme: .day, geometry: nil, robot: record.description,
                               library: runtime)
    defer { renderer.show(onScreen: false) }

    // The brush flags of the physics steps reach the feed with their time.
    let own = OwnView(runtime), history = PhysicsHistory()
    history.show(own.borrowed)
    var step = PhysicsV1(abi: 1, run: 1, sequence: 1, ticks: PhysicsV1.stepTicks, flags: 1 << 7 | 1 << 8,
                         model: mesh.profile)
    own.push(step, into: history)
    step.sequence = 2
    step.ticks += 72_000_000
    own.push(step, into: history)
    let brushes = BrushLayer()
    brushes.controls = BrushControls(try RobotCatalog.robot(record.name).geometry)
    brushes.attach(history.shared)
    brushes.collect(history)
    let fed = brushes.feed.sample!
    precondition(fed.on == SIMD2(1, 1) && abs(fed.seconds.y - 1) < 1e-9, "\(fed)")

    let snapshots = ToldPlace()
    let source = PoseSource()
    source.attach(snapshots)
    let camera = SceneProjection(
      sceneFile: grid, size: CGSize(width: 800, height: 600), pose: [1, 1, 0], quarter: 0, overhead: false,
      zoom: 1, pan: .zero, follow: false)
    let view = SceneViewport(
      sceneFile: grid, camera: camera, pose: [1, 1, 0], history: ScanHistory(api: ScanProjection(runtime)!),
      emitted: 0, showRays: false, showHits: false, showTrail: false, source: source, changedParts: [:],
      brushes: brushes)
    renderer.frame = NSRect(x: 0, y: 0, width: 800, height: 600)
    for _ in 0..<500 where renderer.scene!.rootNode.childNode(withName: "SideA", recursively: true) == nil {
      try await Task.sleep(for: .milliseconds(10))
    }
    let brush = renderer.scene!.rootNode.childNode(withName: "SideA", recursively: true)!
    func angle() -> Float { atan2(brush.simdTransform.columns.0.y, brush.simdTransform.columns.0.x) }
    func frame(_ sequence: UInt64, ticks: UInt64) -> Float {
      snapshots.truth = (BrushTruth(run: 1, sequence: sequence, ticks: ticks, x: 1, y: 1))
      renderer.drawFrame(view)
      _ = renderer.snapshot()
      return angle()
    }
    // 60 frames a second of simulated time, then 20: only the first is within
    // what a brush may turn in a frame.
    var ticks = step.ticks
    var last = frame(1, ticks: ticks)
    for (n, advance) in [(2, 1_200_000), (3, 1_200_000), (4, 3_600_000), (5, 3_600_000)] as [(UInt64, UInt64)] {
      ticks += advance
      let now = frame(n, ticks: ticks)
      let turned = abs(atan2(sin(now - last), cos(now - last)))
      precondition(turned > 0.1 && turned <= Float(ScenePose.step) + 1e-4, "frame \(n): turned \(turned)")
      last = now
    }
    precondition(frame(5, ticks: ticks) == last, "a brush turned while the run stood still")
    brushes.clear()
    precondition(abs(frame(6, ticks: ticks)) < 1e-4, "the brush is not back after a reset")
    try checkBladeTraces(runtime: runtime, model: mesh.profile, controls: brushes.controls!)
    print("SCENE_ROBOT_OK brushes turn between samples, hold when paused, neutral after a reset")
  }

  /// Seen aslant, the station's model stands where the scene has its station and
  /// its marker is gone; from above it is the other way round. A scene without a
  /// station has neither.
  @MainActor static func checkSceneStation(runtime: URL) async throws {
    let record = RobotRecord.all.first { $0.directory == "s50" }!
    let description = record.description
    var scene = madeUpScene(dock: [1, 0.5, Double.pi / 2])
    scene.stationFile = description.deletingLastPathComponent().appendingPathComponent("dock.sdf")
    let renderer = SceneRenderer(sceneFile: scene, theme: .day, geometry: nil, robot: description, library: runtime)
    defer { renderer.show(onScreen: false) }
    let root = renderer.scene!.rootNode
    func node(_ name: String) -> SCNNode? { root.childNode(withName: name, recursively: false) }
    for _ in 0..<500 where node("station") == nil { try await Task.sleep(for: .milliseconds(10)) }
    func draw(overhead: Bool) {
      let camera = SceneProjection(
        sceneFile: scene, size: CGSize(width: 800, height: 600), pose: [1, 1, 0], quarter: 0, overhead: overhead,
        zoom: 1, pan: .zero, follow: false)
      renderer.drawFrame(SceneViewport(
        sceneFile: scene, camera: camera, pose: [1, 1, 0], history: ScanHistory(api: ScanProjection(runtime)!),
        emitted: 0, showRays: false, showHits: false, showTrail: false, changedParts: [:]))
    }
    draw(overhead: false)
    let station = node("station")!
    let ahead = station.simdConvertPosition(SIMD3(100, 0, 0), to: nil)
    precondition(simd_distance(ahead, SIMD3(1, 0.6, 0)) < 1e-4, "\(ahead)")
    precondition(!station.isHidden && node("dockMarker")!.isHidden)
    draw(overhead: true)
    precondition(station.isHidden && !node("dockMarker")!.isHidden)
    scene = madeUpScene()
    renderer.show(scene)
    precondition(node("station") == nil && node("dockMarker") == nil)
    print("SCENE_STATION_OK the model aslant, the marker from above")
  }

  /// The engine's marks reach the floor as one trace for every blade.
  @MainActor private static func checkBladeTraces(runtime: URL, model: UInt32, controls: BrushControls) throws {
    precondition(MemoryLayout<NativeView.Sweep>.stride == 120, "not the engine's mark")
    let own = OwnView(runtime), history = PhysicsHistory()
    history.show(own.borrowed)
    var step = PhysicsV1(abi: 1, run: 1, sequence: 1, ticks: PhysicsV1.stepTicks, flags: 1 << 8, model: model)
    own.push(step, into: history)
    let brushes = BrushLayer()
    brushes.controls = controls
    brushes.attach(history.shared)
    // A quarter of a turn of the brush, the robot moving 4 cm.
    for n in 0...3 {
      step.sequence += 1
      step.ticks += 1_200_000
      own.push(step, into: history)
      own.observe(BrushTruth(run: 1, sequence: UInt64(n + 1), ticks: step.ticks, x: 1 + Double(n) * 0.013, y: 1))
      brushes.collect(history)
    }
    var marks = [NativeView.Sweep](repeating: .init(), count: 256), range = NativeView.SweepRange()
    let count = history.shared!.readSweeps(through: step.ticks, side: 0, after: 0, into: &marks, range: &range)
    precondition(count > 2)
    let blades = Int(marks[0].blades)
    precondition(blades > 1, "one blade")
    // Each blade's end is where the engine has it, apart from the others.
    let tips = (0..<blades).map { marks[0].tip($0) }
    for i in 0..<blades {
      for j in 0..<i { precondition(simd_distance(tips[i], tips[j]) > 0.02) }
    }
    brushes.display(.init(dark: false, overhead: true), main: false, side: true)
    let drawn = brushes.tips.root.childNodes.reduce(0) { $0 + ($1.geometry?.elements[0].primitiveCount ?? 0) }
    let joined = marks[1..<count].filter { $0.join & 2 != 0 }.count
    precondition(drawn == 2 * blades * joined, "\(drawn) triangles for \(blades) blades, \(joined) marks")
  }
}

/// The true place as a check tells it.
private final class ToldPlace: TruePlace, @unchecked Sendable {
  var truth: BrushTruth?
}

/// A physics view of the check's own, in place of the one a run keeps.
@MainActor private final class OwnView {
  private typealias Create = @convention(c) () -> OpaquePointer
  private typealias Free = @convention(c) (OpaquePointer) -> Void
  private typealias Push = @convention(c) (OpaquePointer, UnsafeRawPointer, UInt32, UInt64) -> Int32
  private typealias Observe = @convention(c) (
    OpaquePointer, Double, Double, Double, Double, Double, Double, Double) -> Int32

  private let library: URL
  private let view: OpaquePointer
  private let free: Free, pushCall: Push, observeCall: Observe

  init(_ library: URL) {
    let handle = AppLibrary.handle(library)!
    func symbol<T>(_ name: String, _: T.Type) -> T {
      unsafeBitCast(dlsym(handle, "sweepersim_native_view_\(name)_v1")!, to: T.self)
    }
    self.library = library
    view = symbol("create", Create.self)()
    free = symbol("free", Free.self)
    pushCall = symbol("push", Push.self)
    observeCall = symbol("observe_3d", Observe.self)
  }

  deinit { free(view) }

  var borrowed: NativeView { NativeView(library: library) { [self] in view }! }

  func push(_ step: PhysicsV1, into history: PhysicsHistory) {
    var step = step
    precondition(withUnsafePointer(to: &step) { pushCall(view, $0, 1, 0) } >= 0)
    history.update(lost: 0, eventsLost: 0)
  }

  func observe(_ place: BrushTruth) {
    _ = observeCall(
      view, Double(place.ticks) / 72_000_000, place.x, place.y, place.yaw, place.floorZ + place.z, place.roll,
      place.pitch)
  }
}
