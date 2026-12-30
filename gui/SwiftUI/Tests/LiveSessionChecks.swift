// SPDX-License-Identifier: Apache-2.0
import Foundation
import Observation

extension SessionChecks {
  /// A turn of the scanner is projected for the views, and a stationary robot
  /// still takes newer beams.
  @MainActor static func checkScanProjection(api: ScanProjection) {
    let stationary = ScanHistory(api: api)
    stationary.setTrail([.zero])
    stationary.setBeams([beam(10, 0), beam(369, 359)])
    precondition(stationary.last?.bin == 359 && stationary.last?.tick == 369)
    stationary.setBeams([beam(370, 0, 2), beam(369, 359)])
    precondition(stationary.trail.count == 1 && stationary.beams.map(\.bin) == [0, 359])
    precondition(stationary.last?.bin == 0 && stationary.last?.tick == 370)
    precondition(stationary.beams[0].distance == 2)
    print("LIDAR_STATIONARY_OK 359 -> 0, newer tick retained")
    // A mirrored ray's path and every height survive the projection; a
    // straight one has none.
    let path = [SIMD3(2.0, 1.0, 0.07), SIMD3(1.5, 2.0, 0.01)]
    stationary.setBeams([
      Beam(tick: 1, bin: 0, ox: 0, oy: 0, oz: 0.09, x: 3, y: 2, z: 0.05, distance: 3.6, mirrored: path), beam(2, 1),
    ])
    let turned = stationary.beams[0]
    precondition(turned.mirrored == path && stationary.beams[1].mirrored.isEmpty)
    precondition(turned.origin == SIMD3(0, 0, 0.09) && turned.z == 0.05)
    precondition(turned.straightEnd == path[0] && turned.end == path[1])
    precondition(stationary.beams[1].end == SIMD3(1, 0, 0))
    // As a row has it: four places, of which a turn fills the first two.
    let places = path + [.zero, .zero]
    precondition(Beam.mirrored(turns: 1) { places[$0] } == path && Beam.mirrored(turns: 0) { places[$0] }.isEmpty)
    print("LIDAR_MIRRORED_OK")
  }

  static func beam(_ tick: UInt64, _ bin: Int, _ metres: Double = 1) -> Beam {
    Beam(tick: tick, bin: bin, ox: 0, oy: 0, x: metres, y: 0, distance: metres)
  }

  /// The console panel keeps the newest lines, counts all of them, and shows
  /// the unfinished one last.
  static func checkShownConsole() {
    var shown = ShownConsole()
    let many = (0..<600).map { "line \($0)" }
    shown.take(ConsoleNews(total: 600, lines: Array(many.suffix(512)), waiting: "msh >"))
    precondition(shown.lines.count == 512 && shown.total == 601 && shown.lines.last == "msh >")
    precondition(!shown.differs(from: ConsoleNews(total: 600, lines: [], waiting: "msh >")))
    shown.take(ConsoleNews(total: 601, lines: ["msh >x"], waiting: nil))
    precondition(shown.lines.suffix(2) == ["line 599", "msh >x"] && shown.total == 601)
    shown.take(ConsoleNews(total: 601, lines: [], waiting: "msh >"))
    shown.note("refused")
    precondition(shown.lines.suffix(3) == ["msh >x", "refused", "msh >"] && shown.ended == 601)
    print("CONSOLE_PANEL_OK newest lines, the waiting one last")
  }

  /// Whether `change` has a view that did `read` built again.
  @MainActor static func rebuilds(_ read: () -> Void, _ change: () -> Void) -> Bool {
    nonisolated(unsafe) var told = false
    withObservationTracking(read) { told = true }
    change()
    return told
  }

  /// After the start, the session screen and a change of robot ask the engine
  /// for no robot: each read blocked the window.
  @MainActor static func checkRobotsReadOnce() throws {
    _ = RobotChoice.all
    let engine = RobotCatalog.library
    RobotCatalog.library = URL(fileURLWithPath: "/nowhere/libsweepersim_mac.dylib")
    defer { RobotCatalog.library = engine }
    let robots = RobotChoice.all
    precondition(robots.allSatisfy { $0.engine != nil }, "The engine was asked for the robots again")
    for robot in robots { _ = try RobotCatalog.geometry(of: robot.value).get() }
    print("ROBOTS_READ_ONCE_OK \(robots.count) robots and their figures from the first read")
  }

  /// A view is built again for what it has read and for nothing else: a poll of
  /// a run that stands builds none.
  @MainActor static func checkQuietRun(runtime: URL) async throws {
    let run = RobotRun()
    run.launch(libraryRun(runtime))
    run.sendRobotKey("A")
    try await until { (run.virtualSeconds ?? 0) > 0.3 && run.livePose != nil }
    run.sendRobotKey("A")
    run.togglePause()
    precondition(run.paused && run.phase == L.phasePaused, "Pause shows at the click")
    try await Task.sleep(for: .milliseconds(500))
    run.poll(now: true)
    func all() {
      _ = (run.phase, run.failure, run.log, run.mcuLog, run.virtualSeconds, run.effectiveSpeed, run.livePose?.x)
      _ = (run.poseTrail, run.scanBeams, run.scanner, run.robotMap, run.mcuTransfers, run.traceGaps, run.running)
    }
    precondition(!rebuilds(all) { run.poll(now: true) }, "A run that stands rebuilt a view")
    let before = run.virtualSeconds!
    run.stepRun()
    try await until { !run.stepping && run.virtualSeconds! > before }
    precondition(!rebuilds({ _ = (run.phase, run.log, run.hasPose, run.scanBeamCount) }) { run.poll(now: true) })
    await finish(run)
    precondition(run.phase == L.phaseStopped, run.phase)
    print("QUIET_RUN_OK a view is built again for what it reads, and for nothing else")
  }

  static var room: URL { URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL }
  static func example(beside runtime: URL) -> URL {
    runtime.deletingLastPathComponent().appendingPathComponent("libminimal_universal.dylib")
  }
  /// The smallest example as the whole robot, in the test room.
  static func libraryRun(_ runtime: URL) -> SessionRequest {
    SessionRequest(kind: .firmware, robot: "roborock_s50", scene: room, whole: example(beside: runtime))
  }

  /// Stop the run and wait for its end.
  @MainActor static func finish(_ run: RobotRun) async {
    run.stop()
    try! await until(within: 120) { !run.running }
  }
}
