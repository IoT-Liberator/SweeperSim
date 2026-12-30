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

  /// Start the bench on `image` in the MCU's place, in `scene`.
  @MainActor static func launchBench(
    _ run: RobotRun, image: URL, scene: URL, library: URL
  ) {
    run.launch(
      SessionRequest(
        kind: .bench, robot: "roborock_s50", scene: scene, slots: ["mcu": .vendorImage(image)]),
      library: library,
      recordings: FileManager.default.temporaryDirectory.appendingPathComponent("bench recordings"))
  }

  /// Whether the MCU holds this drive as asked, to the precision it keeps.
  static func commanded(_ state: BenchState?, _ speed: Double, _ turn: Double) -> Bool {
    state.map { abs($0.command[0] - speed) < 1e-6 && abs($0.command[1] - turn) < 1e-6 } ?? false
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
    launchBench(run, image: flash, scene: house, library: runtime)
    try await benchIdle(run)
    // The bench keeps no recording of its states: they have no end.
    precondition(run.rawOutputURL == nil, "the bench records")
    precondition(run.running && run.paused && run.failure == nil, run.failure ?? "bench")
    // MCU Focus may open at any time: a paused bench has its registers.
    precondition(run.bench!.ticks == 0 && run.bench!.register("pc") == 0x0800_0008, "\(run.bench!.ticks) \(run.bench!.registers)")
    precondition(run.bench!.register("sp") == 0x2001_0000 && run.benchCanPlace)
    precondition(run.scanBeams.count == 360 && run.livePose != nil)
    // The house's own start.
    let start = [run.livePose!.x, run.livePose!.y]

    run.stepBench(1)
    try await benchIdle(run)
    precondition(run.bench!.ticks == 1 && run.bench!.register("pc") == 0x0800_000a && run.bench!.register("r0") == 1)
    run.stepBench(72_000)
    try await benchIdle(run)
    precondition(run.bench!.ticks == 72_001 && run.paused)

    run.speed = 4
    run.togglePause()
    precondition(!run.paused && run.phase == L.phaseRunning)
    try await until { (run.bench?.ticks ?? 0) > 20_000_000 }
    run.togglePause()
    precondition(run.paused && run.phase == L.phasePaused)
    try await benchIdle(run)
    // One step from a paused bench is one tick: nothing ran in between.
    let paused = run.bench!.ticks
    run.stepBench(1)
    try await benchIdle(run)
    let frozen = run.bench!.ticks
    precondition(frozen == paused + 1, "\(paused) then \(frozen)")

    // A drive command starts a paused bench; the brake does not.
    run.driveBench(0.18, 0)
    try await until { (run.bench?.ticks ?? 0) > frozen + 10_000_000 }
    precondition(commanded(run.bench, 0.18, 0))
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

    let events = run.mcuRecording.all
    let transfers = try run.mcuRecording.api!.transfersCSV(events)
    precondition(transfers.split(separator: "\n").count == events.count + 1)
    let scanRows = try run.mcuRecording.scan.csv().split(separator: "\n").count
    precondition(scanRows > 1)

    run.reset()
    try await benchIdle(run)
    precondition(run.running && run.paused && run.bench!.ticks == 0)
    precondition(abs(run.livePose!.x - start[0]) < 1e-8)
    run.stop()
    precondition(!run.running && run.phase == L.phaseStopped && run.bench != nil)
    run.reset()
    try await benchIdle(run)
    precondition(run.running && run.bench!.ticks == 0)
    run.stop()

    // A flash image that is none.
    try Data().write(to: flash)
    launchBench(run, image: flash, scene: house, library: runtime)
    try await benchIdle(run)
    precondition(!run.running && run.phase == L.phaseError && run.failure != nil)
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
    func start(at pose: [Double]? = nil) async throws {
      run.stop()
      launchBench(run, image: file, scene: house, library: runtime)
      try await benchIdle(run)
      guard let pose else { return }
      run.placeBench(at: pose)
      try await until { abs((run.livePose?.x ?? .infinity) - pose[0]) < 1e-3 }
    }
    func step(_ ticks: UInt64) async throws {
      run.stepBench(ticks)
      try await benchIdle(run)
    }
    func goal(_ goal: BenchGoal) async throws {
      run.runBench(until: goal)
      try await benchIdle(run)
    }
    func drive(_ speed: Double, _ turn: Double) async throws {
      run.driveBench(speed, turn, resume: false)
      try await until { commanded(run.bench, speed, turn) }
    }
    var state: BenchState { run.bench! }

    try await start()
    precondition(run.paused && state.ticks == 0 && state.register("pc") == 0x0800_3954)
    try await step(1)
    precondition(state.ticks == 1 && state.register("pc") == 0x0800_3956)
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
    let asked = run.mcuRecording.channels[.rx]?.map(\.a) ?? []
    precondition(!asked.isEmpty && asked == Array(repeating: burst, count: asked.count / burst.count).flatMap { $0 })
    precondition(run.mcuRecording.count(.tx) > 0 && state.replies > 0)
    let before = state.replies
    print("OEM_UART_OK \(run.mcuRecording.count(.rx)) B RX, \(run.mcuRecording.count(.tx)) B TX, replies=\(before)")
    try await goal(.reply)
    precondition(state.replies > before && run.mcuRecording.count(.rx) == asked.count + burst.count)
    let previousData = state.dataBytes
    try await goal(.imu)
    precondition(state.dataBytes > previousData)
    precondition(run.mcuRecording.channels[.spi]!.contains { $0.b == 0xd1 })
    precondition(run.mcuRecording.count(.drdy) > 0)
    print("OEM_SPI_OK \(run.mcuRecording.count(.spi)) MOSI/MISO pairs, \(state.dataBytes) B IMU")
    let events = run.mcuRecording.all
    precondition(zip(events, events.dropFirst()).allSatisfy { $0.tick <= $1.tick })
    let transferCSV = try run.mcuRecording.api!.transfersCSV(events)
    precondition(transferCSV.split(separator: "\n").count == events.count + 1)

    try await start()
    precondition(run.running && state.ticks == 0)
    print("RESTART_OK")

    // Turned about: at its start the robot faces its dock.
    try await start(at: [sceneFile.start[0], sceneFile.start[1], sceneFile.start[2] + .pi])
    try await drive(0.18, 0)
    try await step(72_000_000 * 5)
    let straight = state
    precondition(straight.wheels.allSatisfy { $0 > 0 } && straight.pulses.allSatisfy { $0 > 0 })
    precondition(run.mcuRecording.count(.left) > 0 && run.mcuRecording.count(.right) > 0)
    try await drive(0, 0.7)
    try await step(2 * 72_000_000)
    precondition(state.wheels[0] < 0 && state.wheels[1] > 0, "\(state.wheels)")
    precondition(state.gyro[2] > 0)
    try await drive(0, 0)
    try await step(72_000_000)
    precondition(state.row.reports > 0 && state.wheels.allSatisfy { abs($0) < 0.001 })
    print("MOTION_OK TLV7=\(state.row.reports), pulses=\(state.pulses), stop")

    try await start()
    var history: ScanHistory { run.mcuRecording.scan }
    precondition(history.beams.count == 360)
    let shown = try history.csv()
    precondition(shown.contains("\npreview,"))
    try await step(40_000)
    try await step(14_400_000)
    precondition(history.beams.count == 360)
    let swept = try history.csv()
    precondition(!swept.contains("\npreview,"))
    print("LIDAR_OK preview then \(history.beams.count) samples, hits=\(history.hits)")

    run.speed = 0
    for (name, probe) in [("wall", sceneFile.wall), ("stairs", sceneFile.stairs)] {
      guard let at = probe else {
        print("SENSOR_SKIPPED \(name): the scene has no such pose")
        continue
      }
      try await start(at: at)
      run.driveBench(0.18, 0)
      try await until { !run.running || (run.bench?.ticks ?? 0) >= 432_000_000 }
      run.togglePause()
      try await benchIdle(run)
      precondition(commanded(run.bench, 0.18, 0) && run.paused)
      // What the firmware told Linux, its log included.
      let linked = String(decoding: (run.mcuRecording.channels[.tx] ?? []).map(\.a), as: UTF8.self)
      if name == "wall" {
        precondition(state.bumper == 3 && state.cliff == 0 && state.reportedBumper == [1, 1])
        precondition(linked.contains("Bumper On"))
      } else {
        precondition(state.bumper == 0 && state.cliff == 3 && state.reportedCliff == [0, 17])
        precondition(state.duty == [0, 0] && linked.contains("NEED BRAKE"))
      }
      print("SENSOR_OK \(name) PD8/10=\(state.bumper) missing=\(state.cliff) PWM=\(state.duty)")
    }
    run.stop()
  }
}
