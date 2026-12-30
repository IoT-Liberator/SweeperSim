// SPDX-License-Identifier: Apache-2.0
import Foundation

extension SessionChecks {

  @MainActor static func benchIdle(_ run: RobotRun) async throws {
    // Loading, a step or a run in flight; a failed bench is not running.
    try await until { !run.running || (run.bench != nil && !run.benchBusy) }
  }

  @MainActor static func until(within: Double = 30, line: UInt = #line, _ condition: () -> Bool) async throws {
    let start = ProcessInfo.processInfo.systemUptime
    while !condition() {
      precondition(ProcessInfo.processInfo.systemUptime - start < within, "timed out, line \(line)")
      try await Task.sleep(nanoseconds: 5_000_000)
    }
  }

  static func benchRequest(image: URL, scene: URL) -> SessionRequest {
    SessionRequest(kind: .bench, robot: "roborock_s50", scene: scene, flash: image)
  }

  /// Whether the MCU holds this drive as asked, to the precision it keeps.
  static func commanded(_ state: BenchState?, _ speed: Double, _ turn: Double) -> Bool {
    state.map { abs($0.command[0] - speed) < 1e-6 && abs($0.command[1] - turn) < 1e-6 } ?? false
  }

  /// All the run holds of a channel.
  @MainActor static func held(_ run: RobotRun, _ channel: Channel) -> [Transfer] {
    Array(run.transfers(channel, upTo: .max, limit: .max).rows)
  }
  /// All the run holds, in the order of the ticks.
  @MainActor static func held(_ run: RobotRun) -> [Transfer] {
    Channel.allCases.flatMap { held(run, $0) }.sorted { ($0.tick, $0.id) < ($1.tick, $1.id) }
  }
  /// The CSV the app exports.
  @MainActor static func exported(_ run: RobotRun, _ what: Any) -> [Substring] {
    run.handle!.job(what)!.finish()!.split(separator: "\n")
  }
  static var allTransfers: [String: Any] { ["transfers": ["mcu": true, "linux": true, "tick": UInt64.max] as [String: Any]] }

  /// Start over and wait for the new run.
  @MainActor static func startOver(_ run: RobotRun) async throws {
    let before = run.shownRun
    run.reset()
    try await until { run.shownRun != 0 && run.shownRun != before }
    try await benchIdle(run)
  }

  /// The bench as the window drives it, on a few bytes of Thumb written here:
  /// vectors, `adds r0, #1` and a branch back.
  @MainActor static func checkBench(runtime: URL) async throws {
    var image = Data()
    for word: UInt32 in [0x2001_0000, 0x0800_0009] {
      withUnsafeBytes(of: word.littleEndian) { image.append(contentsOf: $0) }
    }
    image.append(contentsOf: [0x01, 0x30, 0xfd, 0xe7])
    let house = URL(fileURLWithPath: "scenes/default/house.json").standardizedFileURL
    let scratch = FileManager.default.temporaryDirectory.appendingPathComponent("bench \(UUID().uuidString)")
    try FileManager.default.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? FileManager.default.removeItem(at: scratch) }
    let flash = scratch.appendingPathComponent("flash.bin")
    try image.write(to: flash)

    var setup = SessionSetup(robot: .resolve("roborock_s50"), bundled: BundledImages(bundle: .main))
    setup.choose(ap: .none)
    let run = RobotRun()
    run.apply(setup)
    precondition(run.isBench && run.hasBoard && !run.hasLinux)
    run.launch(benchRequest(image: flash, scene: house))
    try await benchIdle(run)
    // The bench keeps no recording of its states: they have no end.
    precondition(run.rawOutputURL == nil && run.telemetryURL == nil, "the bench records")
    precondition(run.running && run.paused && run.failure == nil, run.failure ?? "bench")
    // MCU Focus may open at any time: a paused bench has its registers.
    try await until { run.bench!.register("pc") != nil && run.scanBeams.count == 360 && run.livePose != nil }
    precondition(run.bench!.ticks == 0 && run.bench!.register("pc") == 0x0800_0008, "\(run.bench!.ticks) \(run.bench!.registers)")
    precondition(run.bench!.register("sp") == 0x2001_0000 && run.benchCanPlace)
    // The house's own start.
    let start = [run.livePose!.x, run.livePose!.y]

    func stepped(_ ticks: UInt64) async throws {
      let before = run.bench!.ticks
      run.stepBench(ticks)
      precondition(run.benchBusy)
      try await until { !run.benchBusy && run.bench!.ticks == before + ticks }
    }
    try await stepped(1)
    try await until { run.bench!.register("pc") == 0x0800_000a && run.bench!.register("r0") == 1 }
    try await stepped(72_000)
    precondition(run.bench!.ticks == 72_001 && run.paused)

    run.speed = 4
    run.togglePause()
    precondition(!run.paused && run.phase == L.phaseRunning, run.phase)
    try await until { (run.bench?.ticks ?? 0) > 20_000_000 }
    run.togglePause()
    precondition(run.paused && run.phase == L.phasePaused, run.phase)
    try await Task.sleep(for: .milliseconds(500))
    // One step from a paused bench is one tick: nothing ran in between.
    try await stepped(1)
    let frozen = run.bench!.ticks

    // A drive command starts a paused bench; the brake does not.
    run.driveBench(0.18, 0)
    try await until { (run.bench?.ticks ?? 0) > frozen + 10_000_000 }
    precondition(commanded(run.bench, 0.18, 0) && !run.paused)
    run.togglePause()
    try await benchIdle(run)
    run.driveBench(0, 0)
    try await until { commanded(run.bench, 0, 0) }
    precondition(run.paused)
    // No live sample from a standalone bench: the readings come from its reply.
    let readings = RobotReadings(
      words: FinishedRows(runtime), running: true, sample: nil, bench: run.bench, imuBus: "SPI2",
      dataReady: true, lidar: true)
    precondition(readings.tiles.allSatisfy { $0.value != nil })
    precondition(readings.bumperContact == 0)

    // A blocked spot is refused with a reason and the bench goes on; the
    // middle of the floor the scene shows is free.
    run.placeBench(at: [start[0] + 0.1, start[1], 0])
    try await until { run.failure != nil }
    precondition(run.running && run.paused && abs(run.livePose!.x - start[0]) < 1e-6)
    run.failure = nil
    let free = try SceneFile.read(from: house, runtime: runtime).start
    run.placeBench(at: free)
    try await until { abs((run.livePose?.x ?? 0) - free[0]) < 1e-3 && abs(run.livePose!.y - free[1]) < 1e-3 }
    precondition(run.failure == nil && run.paused)

    // Nothing answers a version request here, so this run is paused by hand.
    let before = run.bench!.ticks
    run.runBench(until: .reply)
    precondition(run.benchUntil == .reply && !run.paused)
    try await until { run.bench!.ticks > before }
    run.togglePause()
    try await benchIdle(run)
    precondition(run.benchUntil == nil && run.paused)

    let events = held(run)
    precondition(exported(run, allTransfers).count >= events.count + 1)
    let scanRows = exported(run, "scan").count
    precondition(scanRows > 1)

    try await startOver(run)
    precondition(run.running && run.paused && run.bench!.ticks == 0)
    try await until { abs((run.livePose?.x ?? .infinity) - start[0]) < 1e-8 }
    run.stop()
    try await until { !run.running }
    precondition(run.phase == L.phaseStopped && run.bench != nil, run.phase)
    try await startOver(run)
    precondition(run.running && run.bench!.ticks == 0)
    await finish(run)

    // A flash image that is none.
    try Data().write(to: flash)
    run.launch(benchRequest(image: flash, scene: house))
    try await benchIdle(run)
    precondition(!run.running && run.phase == L.phaseError && run.failure != nil, run.phase)
    print(
      "BENCH_OK synthetic image: step, run, pause, drive, brake, place, reset, stop, "
        + "\(events.count) transfers, \(scanRows - 1) scan rows, details readings")
  }

  /// The same, on the vendor's firmware from your own dump.
  @MainActor static func checkBenchFirmware(runtime: URL, image file: URL, house: URL) async throws {
    let sceneFile = try SceneFile.read(from: house, runtime: runtime)
    var setup = SessionSetup(robot: .resolve("roborock_s50"), bundled: BundledImages(bundle: .main))
    setup.choose(ap: .none)
    let run = RobotRun()
    run.apply(setup)
    run.viewNeedsTrace = true
    func start(at pose: [Double]? = nil) async throws {
      await finish(run)
      run.launch(benchRequest(image: file, scene: house))
      try await benchIdle(run)
      try await until { run.bench?.register("pc") != nil }
      guard let pose else { return }
      run.placeBench(at: pose)
      try await until { abs((run.livePose?.x ?? .infinity) - pose[0]) < 1e-3 }
    }
    func step(_ ticks: UInt64) async throws {
      let before = run.bench!.ticks
      run.stepBench(ticks)
      try await until { !run.benchBusy && run.bench!.ticks == before + ticks }
    }
    func goal(_ goal: BenchGoal) async throws {
      run.runBench(until: goal)
      try await benchIdle(run)
      try await Task.sleep(for: .milliseconds(300))
    }
    /// Give the setpoints and pause at once: they start the bench.
    func drive(_ speed: Double, _ turn: Double) async throws {
      run.driveBench(speed, turn)
      if !run.paused { run.pauseBench() }
      try await until { commanded(run.bench, speed, turn) }
      try await Task.sleep(for: .milliseconds(300))
    }
    var state: BenchState { run.bench! }

    try await start()
    precondition(run.paused && state.ticks == 0 && state.register("pc") == 0x0800_3954)
    try await step(1)
    try await until { state.register("pc") == 0x0800_3956 }
    try await step(72_000)
    precondition(state.ticks == 72_001)
    print("RESET_STEP_OK PC 0x08003954 -> 0x08003956, +1 tick, +72000 ticks")
    try await start()
    try await goal(.reply)
    precondition(run.paused && state.version && state.ready)
    precondition(state.register("vtor") == 0x0800_8800 && state.hclk == 72_000_000)
    precondition(run.mcuLog.contains { $0.contains("Full RAM Test OK") })
    let ports = [
      "usart1.sr", "usart1.brr", "usart1.cr1", "usart1.cr2", "usart1.cr3",
      "usart2.sr", "usart2.brr", "usart2.cr1", "usart2.cr2", "usart2.cr3",
      "spi2.sr", "spi2.cr1", "spi2.cr2",
    ]
    let registers = ports.map { state.register($0) }
    precondition(registers.allSatisfy { $0 != nil })
    precondition([2, 7, 11].allSatisfy { registers[$0] != 0 })
    print("INSPECTOR_OK 23 core registers, VTOR, 13 serial registers")
    let request: [UInt8] = [0xaa, 0x02, 0x01, 0x80, 0x00, 0x2f]
    // The stand-in repeats its four requests until the firmware listens.
    let burst = Array(repeating: request, count: 4).flatMap { $0 }
    let asked = held(run, .rx).map(\.a)
    precondition(!asked.isEmpty && asked == Array(repeating: burst, count: asked.count / burst.count).flatMap { $0 })
    precondition(!held(run, .tx).isEmpty && state.replies > 0)
    // The door the analyzer and the exports ask: newest up to a tick, a window
    // and what came before it.
    let tx = held(run, .tx)
    let middle = tx[tx.count / 2].tick
    let upto = tx.filter { $0.tick <= middle }
    precondition(run.transfers(.tx, upTo: middle, limit: 2).rows.map(\.id) == upto.suffix(2).map(\.id))
    precondition(run.transfers(.tx, upTo: middle, limit: 0).upto == upto.count)
    let window = run.transfers(.tx, from: middle, through: .max)
    precondition(window.before?.id == tx.last { $0.tick < middle }?.id && window.rows.count == tx.filter { $0.tick >= middle }.count)
    precondition(run.newestTransferTick == held(run).last!.tick)
    let before = state.replies
    print("OEM_UART_OK \(held(run, .rx).count) B RX, \(tx.count) B TX, replies=\(before)")
    try await goal(.reply)
    precondition(state.replies > before && held(run, .rx).count == asked.count + burst.count)
    let previousData = state.dataBytes
    try await goal(.imu)
    precondition(state.dataBytes > previousData)
    precondition(held(run, .spi).contains { $0.b == 0xd1 })
    precondition(!held(run, .drdy).isEmpty)
    print("OEM_SPI_OK \(held(run, .spi).count) MOSI/MISO pairs, \(state.dataBytes) B IMU")
    let events = held(run)
    precondition(exported(run, allTransfers).count >= events.count + 1)

    try await start()
    precondition(run.running && state.ticks == 0)
    print("RESTART_OK")

    // Turned about: at its start the robot faces its dock.
    try await start(at: [sceneFile.start[0], sceneFile.start[1], sceneFile.start[2] + .pi])
    try await drive(0.18, 0)
    try await step(72_000_000 * 5)
    let straight = state
    precondition(straight.wheels.allSatisfy { $0 > 0 } && straight.pulses.allSatisfy { $0 > 0 })
    precondition(!held(run, .left).isEmpty && !held(run, .right).isEmpty)
    try await drive(0, 0.7)
    try await step(2 * 72_000_000)
    precondition(state.wheels[0] < 0 && state.wheels[1] > 0, "\(state.wheels)")
    precondition(state.gyro[2] > 0)
    try await drive(0, 0)
    try await step(72_000_000)
    precondition(state.row.reports > 0 && state.wheels.allSatisfy { abs($0) < 0.001 })
    print("MOTION_OK TLV7=\(state.row.reports), pulses=\(state.pulses), stop")

    try await start()
    try await until { run.scanBeams.count == 360 }
    precondition(exported(run, "scan").contains { $0.hasPrefix("preview,") })
    try await step(40_000)
    try await step(14_400_000)
    try await until { !exported(run, "scan").contains { $0.hasPrefix("preview,") } }
    precondition(run.scanBeams.count == 360)
    print("LIDAR_OK preview then \(run.scanBeams.count) samples, hits=\(run.scanBeams.filter { $0.distance > 0 }.count)")

    run.speed = 4
    for (name, probe) in [("wall", sceneFile.wall), ("stairs", sceneFile.stairs)] {
      guard let at = probe else {
        print("SENSOR_SKIPPED \(name): the scene has no such pose")
        continue
      }
      try await start(at: at)
      run.driveBench(0.18, 0)
      try await until(within: 120) { !run.running || (run.bench?.ticks ?? 0) >= 432_000_000 }
      run.togglePause()
      try await benchIdle(run)
      try await Task.sleep(for: .milliseconds(300))
      precondition(commanded(run.bench, 0.18, 0) && run.paused)
      // What the firmware told Linux, its log included.
      let linked = String(decoding: held(run, .tx).map(\.a), as: UTF8.self)
      if name == "wall" {
        precondition(state.bumper == 3 && state.cliff == 0 && state.reportedBumper == [1, 1])
        precondition(linked.contains("Bumper On"))
      } else {
        precondition(state.bumper == 0 && state.cliff == 3 && state.reportedCliff == [0, 17])
        precondition(state.duty == [0, 0] && linked.contains("NEED BRAKE"))
      }
      print("SENSOR_OK \(name) PD8/10=\(state.bumper) missing=\(state.cliff) PWM=\(state.duty)")
    }
    await finish(run)
  }
}
