// SPDX-License-Identifier: Apache-2.0
import Foundation
import Synchronization

extension SessionChecks {
  /// This short OEM capture has no reset. Its independent pin trace gives
  /// the exact timestamps at which the IMU latched the six register words.
  static func checkTelemetry(_ url: URL, drdy: [Transfer], keys: [Transfer]) throws {
    let data = try Data(contentsOf: url)
    let hz: UInt64 = 72_000_000
    var samples = [UInt64](), imu = [UInt64]()
    var keyTicks = [UInt64](), keyLevels = [UInt8]()
    var previousLevels: UInt32?
    data.withUnsafeBytes { (bytes: UnsafeRawBufferPointer) in
      func read<T: FixedWidthInteger & BitwiseCopyable>(_ type: T.Type, _ offset: Int) -> T {
        T(littleEndian: bytes.loadUnaligned(fromByteOffset: offset, as: type))
      }
      precondition(data.starts(with: "RSimTLM1".utf8) && data.suffix(8).elementsEqual("RSimIDX1".utf8))
      precondition(read(UInt32.self, 8) == UInt32(hz) && read(UInt32.self, 12) == 60)
      let entries = Int(read(UInt64.self, data.count - 16))
      let index = data.count - 16 - entries * 16
      var offset = 16, entry = 0
      var previous: UInt64?
      while offset < index {
        let kind = read(UInt16.self, offset)
        let length = Int(read(UInt16.self, offset + 2))
        let tick = read(UInt64.self, offset + 8)
        let body = offset + 16
        precondition(tick >= (previous ?? 0) && body + length <= index)
        if kind != 255 && previous.map({ $0 / hz }) != tick / hz {
          precondition(entry < entries && read(UInt64.self, index + entry * 16) == tick)
          precondition(read(UInt64.self, index + entry * 16 + 8) == UInt64(offset))
          entry += 1
        }
        switch kind {
        case 1:
          precondition(length == 560)
          // All three headers carry the same board tick in OEM mode.
          for start in [body, body + 232, body + 232 + 144] {
            precondition(read(UInt64.self, start + 24) == tick)
          }
          samples.append(tick)
        case 2:
          precondition(length == 12)
          imu.append(tick)
        case 3:
          precondition(length == 8)
          let changed = read(UInt32.self, body)
          let levels = read(UInt32.self, body + 4)
          if let previousLevels {
            precondition(changed != 0 && changed == (previousLevels ^ levels))
          } else {
            precondition(changed == 0x0fff_ffff)
          }
          if ((previousLevels ?? 0) ^ levels) & 7 != 0 {
            keyTicks.append(tick)
            keyLevels.append(UInt8(levels & 7))
          }
          previousLevels = levels
        case 255: precondition(length == 0 && body == index)
        default: preconditionFailure("Unexpected telemetry record \(kind)")
        }
        previous = tick
        offset = body + length
      }
      precondition(entry == entries && read(UInt16.self, index - 16) == 255)
    }
    // The file tells the motion processor's clock, which was some 2.5 s on when
    // the run began; the rows tell the run's, with what came before at its start.
    precondition(!keys.isEmpty && keyTicks.count == keys.count && keyLevels == keys.map(\.a))
    let lead = keyTicks[0] - keys[0].tick
    precondition(lead > 2 * hz && lead <= 5 * hz / 2, "\(lead)")
    func inTheRun(_ tick: UInt64) -> UInt64 { tick > lead ? tick - lead : 0 }
    precondition(keyTicks.map(inTheRun) == keys.map(\.tick))
    let rises = drdy.filter { $0.a == 1 }.map(\.tick)
    precondition(!rises.isEmpty && imu.map(inTheRun) == rises)
    // The samples pause once while the firmware powers up the gyro; from the
    // end of that start-up they come every 10 ms.
    let pauses = zip(imu, imu.dropFirst()).filter { $1 - $0 != hz / 100 }
    precondition(pauses.count <= 1 && pauses.allSatisfy { $0.0 < 2 * hz && $0.1 - $0.0 <= hz * 8 / 100 }, "\(pauses)")
    let step = PhysicsV1.stepTicks
    precondition(samples.count > 3 && samples[0] < step)
    for (i, tick) in samples.enumerated() {
      let firstStepAtOrAfter = (UInt64(i) * (hz / 60) + step - 1) / step
      precondition(tick == samples[0] + firstStepAtOrAfter * step)
    }
    precondition(samples.last! + hz / 60 + step >= imu.last!)
    print("TELEMETRY_OK \(samples.count) frames at 60 Hz, \(imu.count) IMU samples at 100 Hz, \(keyTicks.count) key transitions")
  }

  /// Boot the OEM image inside this process, through the path the app uses.
  @MainActor static func checkBoard(
    frameworks: URL, root: String, firmware: String, scene: URL, recordings: URL
  ) async throws {
    let board = SessionRequest(
      kind: .board, robot: "roborock_s50", scene: scene,
      slots: [
        "ap": .bootDirectory(URL(fileURLWithPath: root, isDirectory: true), kernel: nil),
        "mcu": .vendorImage(URL(fileURLWithPath: firmware)),
      ],
      unicornLibrary: frameworks.appendingPathComponent("libunicorn.2.dylib"),
      shimDirectory: frameworks, seconds: 6)
    // The window of an app built with these images: it asks for the robot's map.
    let run = RobotRun(bundled: BundledImages(firmware: firmware, linuxRoot: root, frameworks: frameworks))
    precondition(run.hasLinux)
    // The robot's own MCU reports its pins from the reset on.
    run.traceMCU = true
    run.launch(
      board, library: frameworks.appendingPathComponent("libsweepersim_engine.dylib"),
      recordings: recordings)
    precondition(run.running, run.log.joined(separator: "\n"))
    func virtual() -> Double { run.virtualSeconds ?? 0 }
    try await until(within: 600) { !run.running || virtual() >= 1 }
    run.togglePause()
    precondition(run.paused)
    // Output already in flight may still arrive: the clock stands once two
    // looks, a quarter of a second apart, find it where it was.
    var frozen = -1.0
    var looked = ProcessInfo.processInfo.systemUptime
    try await until(within: 60) {
      let now = ProcessInfo.processInfo.systemUptime
      guard now - looked >= 0.25 else { return false }
      defer { (frozen, looked) = (virtual(), now) }
      return virtual() == frozen
    }
    precondition(run.running)
    run.sendRobotKey("A")
    run.sendUART0("echo native")
    run.togglePause()
    try await until(within: 600) { !run.running }
    let recorded = run.rawOutputURL!
    let telemetry = recorded.deletingPathExtension().appendingPathExtension("tlm")
    defer {
      try? FileManager.default.removeItem(at: recorded)
      try? FileManager.default.removeItem(at: telemetry)
    }
    let text = String(decoding: try Data(contentsOf: recorded), as: UTF8.self)
    precondition(run.phase == L.phaseFinished, run.phase + "\n" + String(text.suffix(600)))
    let expected = [
      "Linux version 3.4.39", #""type":"state","state":"paused""#, "CONTROL_KEY key=A ack=true",
      "CONTROL_UART0 queued=12", "UART2 AP_TX=", "CLOCK {",
    ]
    let missing = expected.filter { !text.contains($0) }
    precondition(missing.isEmpty, "\(missing)")
    // Nothing advanced while it was paused: it went on where it had paused.
    let states = try text.split(separator: "\n").filter { $0.contains(#""type":"state""#) }.map {
      try JSONSerialization.jsonObject(with: Data($0.utf8)) as! [String: Any]
    }
    func time(_ line: [String: Any]) -> UInt64 { (line["t_ns"] as! NSNumber).uint64Value }
    let pause = states.firstIndex { $0["state"] as? String == "paused" && time($0) > 0 }!
    precondition(
      states[pause + 1]["state"] as? String == "running" && time(states[pause]) == time(states[pause + 1]),
      "\(states[pause]) then \(states[pause + 1])")
    // Nothing has started the scanner's motor this early, so it measures nothing.
    precondition(virtual() >= 6 && run.livePose != nil)
    precondition(run.scanner == .stopped && run.scanBeams.isEmpty)
    precondition(!run.mcuLog.isEmpty && run.liveLedPwmPct != nil)
    let traced = run.mcuRecording
    // Traced for the analyzer, recorded as a run that is not.
    let asked = [#""type":"tracing""#, #""type":"channel""#, "MCU_EVENTS", "LINUX_EVENTS", "PANEL_HIGH_PCT"]
    precondition(asked.filter(text.contains).isEmpty && run.mcuTransfers == traced.total)
    for channel in [Channel.console, .tx, .rx, .spi, .drdy] {
      let list = traced.channels[channel] ?? []
      precondition(!list.isEmpty, channel.title(run.board))
      precondition(zip(list, list.dropFirst()).allSatisfy { $0.tick <= $1.tick }, channel.title(run.board))
    }
    try checkTelemetry(telemetry, drdy: traced.channels[.drdy]!, keys: traced.channels[.keys] ?? [])
    // The console channel carries the text of the MCU log lines.
    let spoken = Set(run.mcuLog.map { $0.trimmingCharacters(in: .whitespaces) })
    let wire = String(decoding: traced.channels[.console]!.map(\.a), as: UTF8.self)
    let first = wire.split(whereSeparator: \.isNewline).first?.trimmingCharacters(in: .whitespaces) ?? ""
    precondition(spoken.contains(first), first + " / " + (run.mcuLog.first ?? ""))
    precondition(traced.all.first!.tick < 72_000 && traced.all.last!.tick > 5 * 72_000_000)
    let bounded = Recording(api: traced.api)
    bounded.limit = 1000
    bounded.append(rows: rows((0..<2500).map { [UInt64($0), UInt64($0 % 2 == 0 ? 2 : 4), 1, 2] }))
    precondition(bounded.total == 2500 && bounded.all.count <= 1000 && bounded.all.last?.tick == 2499)
    precondition(bounded.count(.tx) + bounded.count(.spi) == bounded.all.count)
    precondition(bounded.all.first?.id == 2500 - bounded.all.count)
    // The app asks for the robot's map before the first tick; six seconds
    // is before the robot's application has mapped anything.
        precondition(run.robotMap.status != nil && run.robotMap.grid == nil, "\(String(describing: run.robotMap.status))")
    print("ROBOT_MAP_BOARD_OK status \(run.robotMap.status!) at \(run.robotMap.time ?? 0) s")
    print(
      "MCU_TRACE_OK \(traced.total) transfers from tick \(traced.all.first!.tick): "
        + [Channel.console, .tx, .rx, .spi, .drdy].map { "\($0.title(run.board)) \(traced.count($0))" }
        .joined(separator: ", "))
    print(
      "NATIVE_BOARD_OK \(virtual()) s in process, pause held at \(frozen) s, "
        + "\(run.mcuLog.count) MCU lines, \(text.utf8.count) B recorded")
  }

  @MainActor static func checkProcessorSelection(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("profile \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    // Exercise both public S50 execution modes in independent sessions.
    guard let dir = ProcessInfo.processInfo.environment["SWEEPERSIM_NODE_EXAMPLE_DIR"] else { return }
    let libraries = URL(fileURLWithPath: dir)
    let edge = String(repeating: "#", count: 40)
    let inside = "#" + String(repeating: ".", count: 38) + "#"
    let scene = scratch.appendingPathComponent("room")
    try Data(("lidar 40 40 0.1 2 2 0 " + edge + String(repeating: inside, count: 38) + edge).utf8).write(to: scene)
    let desktop = scratch.appendingPathComponent("gui/SwiftUI")
    try fm.createDirectory(at: desktop, withIntermediateDirectories: true)
    try Data().write(to: desktop.appendingPathComponent("LinuxPanel.swift"))
    let bundled = BundledImages(firmware: nil, linuxRoot: nil, frameworks: libraries)
    try await checkCloudInPause(
      bundled: bundled, scene: scene, runtime: runtime, into: scratch.appendingPathComponent("recordings"))
    for board in [false, true] {
      let run = RobotRun(bundled: bundled)
      precondition(run.physics.latest == nil && run.scanBeams.isEmpty)
      var setup = SessionSetup(robot: .resolve("roborock_s50"), bundled: bundled)
      if board { setup.wholeRobot = false }
      setup.libraryBoard = board
      run.apply(setup)
      let profile = run.robot
      var job = try run.setup.request(scene: scene, bundled: bundled)
      precondition(job.kind == (board ? .board : .firmware) && job.slots.keys.sorted() == ["ap", "mcu"])
      job.seconds = board ? 0.7 : 0.6
      run.launch(job, library: runtime, recordings: scratch.appendingPathComponent("recordings"))
      precondition(run.running, run.failure ?? run.phase)
      precondition(run.robot == profile)
      // A running session keeps its own choices.
      var other = setup
      other.libraryBoard.toggle()
      run.apply(other)
      precondition(run.setup == setup)
      if !board { run.sendRobotKey("A") }
      try await until(within: 120) { !run.running }
      precondition(run.failure == nil && run.phase == L.phaseFinished, run.failure ?? run.phase)
      if !board {
        let upper = 359
        precondition(run.scanBeams.count == upper + 1 && run.scanBeams.last?.bin == upper)
        let missing = run.scanBeams.filter { $0.distance == 0 }
        precondition(missing.allSatisfy { $0.x == $0.ox && $0.y == $0.oy })
        precondition(run.scanBeams.allSatisfy { $0.distance == 0 || $0.distance > 1 })
        precondition(missing.map(\.bin) == Array(99...105) + Array(223...230) + Array(350...355))
        print("LIDAR_COVER_OK", profile.value, missing.count, run.scanBeams.count)
      } else {
        precondition(run.log.contains { $0.contains("UART2 AP_TX=28 MCU_TX=7") })
      }
      print("PROFILE_DEMO_OK", profile.value, board ? "board" : "firmware", run.scanBeams.count)
    }
    // Every robot of the list drives on the example.
    for robot in RobotChoice.all {
      let run = RobotRun(bundled: bundled)
      run.apply(SessionSetup(robot: robot, bundled: bundled))
      var job = try run.setup.request(scene: scene, bundled: bundled)
      precondition(job.kind == .firmware)
      job.seconds = 3
      run.launch(job, library: runtime, recordings: scratch.appendingPathComponent("recordings"))
      run.sendRobotKey("A")
      try await until(within: 120) { !run.running }
      precondition(run.failure == nil && run.phase == L.phaseFinished, run.failure ?? run.phase)
      let moved = run.livePose.map { hypot($0.x - 2, $0.y - 2) } ?? 0
      let hits = run.scanBeams.filter { $0.distance > 0 }.count
      print(String(
        format: "ROBOT_DEMO %@ moved %.3f m, rays %d, beams %d, hits %d, scanner %@", robot.value, moved,
        run.scanBeams.count, hits, String(describing: run.scanner)))
      precondition(moved > 0.05, "\(robot.value) does not drive")
      // The cloud was not shown: it is taken as the run ends.
      precondition(hits == 0 || run.cloud.count > 0, "\(robot.value): echoes and no cloud")
    }
  }

  /// Nothing of the cloud is read while it is not shown; switched on, also in a
  /// pause, it brings all since the start.
  @MainActor private static func checkCloudInPause(bundled: BundledImages, scene: URL, runtime: URL, into: URL)
    async throws
  {
    let run = RobotRun(bundled: bundled)
    run.apply(SessionSetup(robot: .resolve("roborock_s50"), bundled: bundled))
    var job = try run.setup.request(scene: scene, bundled: bundled)
    job.seconds = 60
    run.launch(job, library: runtime, recordings: into)
    run.sendRobotKey("A")
    try await until(within: 120) { (run.virtualSeconds ?? 0) > 3 && run.scanBeams.contains { $0.distance > 0 } }
    run.togglePause()
    try await Task.sleep(for: .milliseconds(500))
    precondition(run.paused && run.cloud.count == 0, "read while not shown: \(run.cloud.count)")
    run.wantsCloud = true
    try await until(within: 20) { run.cloud.count > 100 }
    let held = run.cloud.count
    run.wantsCloud = false
    run.stop()
    try await until(within: 120) { !run.running }
    precondition(run.cloud.count >= held, "\(held) then \(run.cloud.count)")
    run.clear()
    precondition(run.cloud.count == 0)
    print("CLOUD_RUN_OK \(held) points on switching on in a pause")
  }

  /// A firmware library that never returns from its constructor is named, and no
  /// run starts after it. It ends the checks: the process leaves as the app does.
  @MainActor static func checkHungLibrary(runtime: URL) async throws {
    let temp = FileManager.default.temporaryDirectory.appendingPathComponent("hung-\(getpid())")
    try FileManager.default.createDirectory(at: temp, withIntermediateDirectories: true)
    let source = temp.appendingPathComponent("hangs.c")
    try "#include <unistd.h>\n__attribute__((constructor)) static void hang(void) { for (;;) pause(); }\n"
      .write(to: source, atomically: true, encoding: .utf8)
    let library = temp.appendingPathComponent("hangs.dylib")
    let compiler = Process()
    compiler.executableURL = URL(fileURLWithPath: "/usr/bin/cc")
    compiler.arguments = ["-shared", "-o", library.path, source.path]
    try compiler.run()
    compiler.waitUntilExit()
    precondition(compiler.terminationStatus == 0)
    // A chip that halts at once.
    let image = temp.appendingPathComponent("mcu.bin")
    try Data([0, 0, 1, 0x20, 9, 0, 0, 8, 0, 0x20, 0, 0x47]).write(to: image)

    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
    let hung = SessionRequest(
      kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(library)], seconds: 1)
    let next = SessionRequest(
      kind: .bench, robot: "roborock_s50", scene: scene, slots: ["mcu": .image(image)], seconds: 0)
    let done = Mutex<String?>(nil)
    Thread.detachNewThread {
      do {
        let first = try EngineSession(NativeRuntime.open(library: runtime), configuration: hung.configuration(pace: 0, record: nil))
        var why = "started"
        do { try first.command(.start) } catch { why = error.localizedDescription }
        try first.command(.stop)
        do {
          _ = try EngineSession(
            NativeRuntime.open(library: runtime), configuration: next.configuration(pace: 0, record: nil))
          why = "the next run was made"
        } catch {
          if error.localizedDescription != why { why = "the next run: \(error.localizedDescription)" }
        }
        done.withLock { $0 = why }
      } catch { done.withLock { $0 = "failed: \(error)" } }
    }
    try await until(within: 90) { done.withLock { $0 } != nil }
    let why = done.withLock { $0 }!
    precondition(why.contains(library.path) && why.contains("still loading"), why)
    print("HUNG_LIBRARY_OK named, and no run starts after it")
    fflush(stdout)
    try FileManager.default.removeItem(at: temp)
    NativeRuntime.leaveIfLibraryStuck(library: runtime)
    preconditionFailure("The checks did not leave")
  }
}
