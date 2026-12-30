// SPDX-License-Identifier: Apache-2.0
import Foundation
import Observation

extension SessionChecks {
  /// The consoles keep their newest lines and count all of them, the scanner
  /// follows what it is told, and a stationary robot still takes newer beams.
  @MainActor static func checkConsolesAndScanner(api: TraceLibrary) {
    let count = 100_003
    var told = RunUpdate()
    for i in 0..<count {
      told.linux.append("Linux \(i)")
      told.mcu.append("MCU \(i)")
    }
    let linux = ((count - 512)..<count).map { "Linux \($0)" }
    let mcu = ((count - 512)..<count).map { "MCU \($0)" }
    precondition(told.linux.total == count && told.linux.lines == linux && told.mcu.lines == mcu)
    let run = RobotRun()
    run.apply(told)
    precondition(run.log == linux && run.mcuLog == mcu)
    precondition(run.logRevision == count && run.mcuLogRevision == count)
    var next = RunUpdate()
    next.linux.append("next")
    next.mcu.append("next MCU")
    run.apply(next)
    precondition(run.logRevision == count + 1 && run.mcuLogRevision == count + 1)
    precondition(run.log == Array(linux.dropFirst()) + ["next"])
    precondition(run.mcuLog == Array(mcu.dropFirst()) + ["next MCU"])
    print("CONSOLES_OK \(count) lines, 512 kept a console")

    precondition(run.scanner == nil)
    var scan = RunUpdate()
    scan.scanner = .turning(rpm: 300.02)
    scan.beams = [beam(1, 10), beam(2, 11)]
    scan.led = 40
    run.apply(scan)
    precondition(run.scanner == .turning(rpm: 300.02) && run.scanBeams.count == 2 && run.liveLedPwmPct == 40)
    var stop = RunUpdate()
    stop.scanner = .stopped
    stop.beams = []
    run.apply(stop)
    precondition(run.scanner == .stopped && run.scanBeams.isEmpty)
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

  /// The run hands the window an update every 50 ms. A view is built again for
  /// what it has read and for nothing else.
  @MainActor static func checkQuietRun(api: TraceLibrary) {
    let run = RobotRun(trace: api)
    func pose() -> RunUpdate {
      var update = RunUpdate()
      update.pose = sweepersim_pose_v1(ns: 0, x: 1, y: 2, yaw: 0)
      return update
    }
    func sweep(_ tick: UInt64) -> RunUpdate {
      var update = RunUpdate()
      update.beams = [beam(tick, 10, Double(tick))]
      return update
    }
    run.apply(pose())
    run.apply(sweep(1))
    func all() {
      _ = (run.phase, run.failure, run.log, run.mcuLog, run.virtualSeconds, run.effectiveSpeed, run.livePose?.x)
      _ = (run.poseTrail, run.scanBeams, run.scanner, run.robotMap, run.mcuRecording.total, run.traceGaps)
    }
    precondition(!rebuilds(all) { run.apply(RunUpdate()) }, "An empty update rebuilt a view")
    precondition(!rebuilds({ _ = run.livePose?.x }) { run.apply(pose()) }, "A standing robot rebuilt a view of its pose")
    precondition(rebuilds({ _ = run.scanBeams }) { run.apply(sweep(2)) })
    precondition(
      !rebuilds({ _ = (run.phase, run.log, run.hasPose, run.scanBeamCount) }) { run.apply(sweep(3)) },
      "A sweep rebuilt views that do not show it")
    var event = RunUpdate()
    event.transfers = [TraceLibrary.Row(tick: 100, channel: 8, a: 1, b: 0)]
    precondition(rebuilds({ _ = run.mcuRecording }) { run.apply(event) }, "A transfer did not reach its view")
    print("QUIET_RUN_OK a view is built again for what it reads, and for nothing else")
  }

  /// The door the analyzer, the byte list and the exports ask for transfers.
  @MainActor static func checkTransferDoor(api: TraceLibrary) {
    let run = RobotRun(trace: api)
    var update = RunUpdate()
    update.transfers = rows([[100,2,1,0], [200,8,1,0], [300,2,2,0], [300,2,3,0], [400,8,0,0], [500,2,4,0]])
    run.apply(update)
    func asked(_ channel: Channel, _ tick: UInt64, _ limit: Int) -> ([UInt8], Int) {
      let answer = run.transfers(channel, upTo: tick, limit: limit)
      return (answer.rows.map(\.a), answer.upto)
    }
    precondition(asked(.tx, .max, .max) == ([1,2,3,4], 4))
    precondition(asked(.tx, 300, 2) == ([2,3], 3), "the newest up to a tick, and how many there are")
    precondition(asked(.tx, 99, 5) == ([], 0) && asked(.tx, 300, 0) == ([], 3) && asked(.rx, .max, 1) == ([], 0))
    func window(_ channel: Channel, _ from: UInt64, _ through: UInt64) -> (UInt8?, [UInt8]) {
      let answer = run.transfers(channel, from: from, through: through)
      return (answer.before?.a, answer.rows.map(\.a))
    }
    precondition(window(.tx, 300, 400) == (1, [2,3]) && window(.tx, 0, 100) == (nil, [1]))
    precondition(window(.keys, 450, 500) == (0, []), "a level carried into a quiet window")
    precondition(run.mcuRecording.newestTick == 500)
    let all = Channel.allCases.map { run.transfers($0, upTo: .max, limit: .max).rows }
    precondition(Transfer.inOrder(all).map(\.id) == Array(0..<6), "the export's order")
    precondition(rebuilds({ _ = run.transfers(.tx, upTo: .max, limit: 1) }) {
      var more = RunUpdate()
      more.transfers = self.rows([[600,2,5,0]])
      run.apply(more)
    }, "A transfer did not reach who asked")
    print("TRANSFER_DOOR_OK newest up to a tick, a window and what came before, the export's order")
  }

  /// The pin channels' names as the analyzer's lanes take them, and the
  /// recording of the Linux serial lines and the panel keys.
  @MainActor static func checkPinChannels(api: TraceLibrary) throws {
    let named: [(String, Channel?)] = [
      ("mcu.usart1.tx", .console), ("mcu.usart2.rx", .rx), ("mcu.imu.drdy", .drdy), ("panel.keys", .keys),
      ("bumpers", .bumper), ("ap.uart0.tx", .uart0Tx), ("ap.scanner", .scanner), ("ap.two_wire", nil),
      ("ap.two.spi22", nil),
    ]
    for (name, channel) in named { precondition(RunTranslation.channel(name) == channel, name) }
    let run = RobotRun(trace: api)
    var update = RunUpdate()
    update.transfers = [
      [100, 8, 1, 0], [200, 1, 65, 0], [300, 8, 0, 0], [700, 10, 76, 0], [790, 11, 13, 0], [3000, 12, 250, 22],
      [3100, 12, 250, 200], [3200, 10, 10, 0],
    ].map { TraceLibrary.Row(tick: $0[0], channel: $0[1], a: $0[2], b: $0[3]) }
    run.apply(update)
    let rec = run.mcuRecording
    precondition(rec.total == 8 && rec.count(.keys) == 2 && rec.count(.console) == 1)
    precondition(rec.count(.uart0Tx) == 2 && rec.count(.uart0Rx) == 1 && rec.count(.scanner) == 2)
    precondition(held(rec, .scanner).map(\.b) == [22, 200] && held(rec, .scanner).allSatisfy { $0.a == 250 })
    precondition(held(rec, .uart0Tx).map(\.a) == [76, 10] && held(rec, .uart0Rx).first?.tick == 790)
    precondition(held(rec, .keys).map(\.a) == [1, 0] && Channel.keys.level && !Channel.scanner.level)
    let csv = try api.transfersCSV(held(rec, .scanner))
    precondition(csv.contains(",LiDAR UART,FA,22\n"))
    // A span that was not recorded has its own row, between the transfers.
    var gaps = TraceGaps()
    gaps.stop(at: 144)
    gaps.start(at: 216)
    let marked = try api.transfersCSV(held(rec, .keys), gaps: gaps).split(separator: "\n").dropFirst()
    precondition(
      marked.map { String($0) } == [
        "100,0.001389,Buttons A·B·C,01,", "144,0.002000,Not recorded,216,", "300,0.004167,Buttons A·B·C,00,",
      ], "\(marked)")
    print("PIN_CHANNELS_OK names, recording of uart0 tx/rx, scanner bursts and keys")
  }

  @MainActor static func checkTraceRetention(api: TraceLibrary) throws {
    let tape = Recording(api: api)
    tape.limit = 4
    tape.wide = true
    tape.append(rows: rows((0..<6).map { [100, 2, UInt64($0), 0] }))
    precondition(held(tape).map(\.id) == [4,5] && held(tape, .tx).map(\.id) == [4,5])
    tape.append(rows: rows([[100,9,3,0], [100,9,1,0]]))
    precondition(held(tape, .bumper).map(\.a) == [3,1] && tape.count(.tx) == 2)
    tape.append(rows: rows([[100,1,65,0], [100,1,13,0], [100,1,10,0], [100,1,66,0], [100,12,249,230]]))
    precondition(held(tape).map(\.id) == [11,12] && tape.count(.bumper) == 0 && tape.count(.tx) == 0)
    tape.append(rows: rows([[101,1,67,0], [101,1,10,0]]))
    precondition(held(tape).count == Channel.allCases.reduce(0) { $0 + tape.count($1) })
    let last = Recording(api: api)
    last.limit = 1
    last.append(rows: rows([[100,2,1,0], [100,4,0,1]]))
    precondition(last.total == 2 && held(last).count == last.count(.tx) + last.count(.spi))
    print("TRACE_RETENTION_OK same-tick 2/2, stable IDs and bumper")
  }

  /// All a recording holds of a channel.
  static func held(_ recording: Recording, _ channel: Channel) -> [Transfer] {
    Array(recording.transfers(channel, upTo: .max, limit: .max).rows)
  }
  /// All a recording holds, in the order it came.
  static func held(_ recording: Recording) -> [Transfer] {
    Transfer.inOrder(Channel.allCases.map { recording.transfers($0, upTo: .max, limit: .max).rows })
  }

  static func rows(_ rows: [[UInt64]]) -> [TraceLibrary.Row] {
    rows.map { TraceLibrary.Row(tick: $0[0], channel: $0[1], a: $0[2], b: $0[3]) }
  }

  /// Lost physics samples are counted apart from the other rows that were
  /// lost: the engine's own loss mark, and what a long run no longer keeps.
  @MainActor static func checkLostRows(runtime: URL) async throws {
    var mark = sweepersim_mark_v1()
    mark.kind = UInt32(SWEEPERSIM_MARK_LOSS)
    mark.value = 5
    var translation = RunTranslation(run: 1)
    var told = RunUpdate()
    translation.take(marks: [mark], &told)
    precondition(told.eventsLost == 5 && told.samplesLost == 0, "\(told.eventsLost) events, \(told.samplesLost) samples")

    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
    let library = runtime.deletingLastPathComponent().appendingPathComponent("libminimal_universal.dylib")
    let request = SessionRequest(
      kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(library)], seconds: 60)
    let session = try EngineSession(NativeRuntime.open(library: runtime), configuration: request.configuration(pace: 0, record: nil))
    try session.command(.start)
    try session.command(.resume)
    try await until(within: 120) { (try? session.command(.info).ns) ?? 0 >= 60_000_000_000 }
    var update = RunUpdate()
    try translation.collect(session, into: Snapshots(), &update)
    let steps = Int(update.physics.last!.sequence)
    precondition(
      update.samplesLost > 0 && update.samplesLost == steps - update.physics.count,
      "\(update.samplesLost) samples lost of \(steps), \(update.physics.count) here, \(update.eventsLost) events")
    let run = RobotRun()
    run.physics.attach(library: runtime)
    run.apply(update)
    run.apply(told)
    precondition(
      run.physics.dropped == UInt64(update.samplesLost) && run.physics.eventsLost == UInt64(update.eventsLost + 5))
    print("LOST_ROWS_OK \(update.samplesLost) samples and \(update.eventsLost + 5) events, apart")
  }

  /// The consoles from their rows: the MCU alone tells its terminal byte by
  /// byte, a prompt included; the others tell lines.
  @MainActor static func checkConsoleRows() {
    func name(_ text: String) -> sweepersim_name_v1 {
      var row = sweepersim_name_v1()
      row.list = UInt32(SWEEPERSIM_CHANNEL_NAMES)
      withUnsafeMutableBytes(of: &row.name) { $0.copyBytes(from: Array(text.utf8)) }
      return row
    }
    func pins(_ text: String) -> [sweepersim_pin_v1] {
      text.utf8.map {
        var row = sweepersim_pin_v1()
        row.value = UInt32($0)
        return row
      }
    }
    func line(_ text: String, ends: Bool) -> sweepersim_console_v1 {
      var row = sweepersim_console_v1()
      row.length = UInt16(text.utf8.count)
      row.ends = ends ? 1 : 0
      withUnsafeMutableBytes(of: &row.bytes) { $0.copyBytes(from: Array(text.utf8)) }
      return row
    }
    let run = RobotRun()
    var alone = RunTranslation(run: 1, byteTerminal: true)
    alone.take(names: [name("mcu.usart1.tx")][...])
    func tell(_ text: String) {
      var update = RunUpdate()
      alone.take(pins: pins(text), lost: 0, &update)
      // Its console rows say the same lines a second time.
      alone.take(console: [line(String(text.prefix(16)), ends: true)], &update)
      run.apply(update)
    }
    tell("ab\r\nmsh >")
    precondition(run.mcuLog == ["ab", "msh >"] && run.mcuLogRevision == 2, "\(run.mcuLog)")
    run.apply(RunUpdate())
    precondition(run.mcuLog == ["ab", "msh >"])
    tell("x")
    precondition(run.mcuLog == ["ab", "msh >x"] && run.mcuLogRevision == 2, "\(run.mcuLog)")
    tell("\nmsh >")
    precondition(run.mcuLog == ["ab", "msh >x", "msh >"] && run.mcuLogRevision == 3, "\(run.mcuLog)")
    // A full line goes on in the next one, the waiting prompt's included.
    tell(String(repeating: "y", count: 200) + "\n")
    precondition(run.mcuLog.count == 4 && run.mcuLog[2].utf8.count == 200 && run.mcuLog[3] == "yyyyy", "\(run.mcuLog.count)")

    var board = RunTranslation(run: 2, mcuConsole: "mcu.usart1.tx")
    board.take(names: [name("mcu.usart1.tx")][...])
    let boardRun = RobotRun()
    var update = RunUpdate()
    board.take(console: [line("ab", ends: false), line("cd\r\n", ends: true), line("ef", ends: false)], &update)
    boardRun.apply(update)
    precondition(boardRun.mcuLog == ["abcd"], "\(boardRun.mcuLog)")
    // The run names the channel of its MCU console: a link's, for one.
    var link = RunTranslation(run: 3, mcuConsole: "linux.radio_link")
    link.take(names: [name("linux.radio_link")][...])
    let linkRun = RobotRun()
    var told = RunUpdate()
    link.take(console: [line("to the robot: dock", ends: true)], &told)
    linkRun.apply(told)
    precondition(linkRun.mcuLog == ["to the robot: dock"] && linkRun.log.isEmpty, "\(linkRun.log)")
    // A map on one line shows its start.
    var long = RunUpdate()
    let row = String(repeating: "#", count: 48)
    board.take(console: Array(repeating: line(row, ends: false), count: 9) + [line(row, ends: true)], &long)
    precondition(long.mcu.lines == ["ef" + String(repeating: "#", count: 198) + "…"], "\(long.mcu.lines)")
    // A transfer is listed at the run's time, not at its processor's tick.
    var pin = sweepersim_pin_v1()
    (pin.tick, pin.ns) = (180_036_000, 1_000_000)
    var transfers = RunUpdate()
    board.take(pins: [pin], lost: 0, &transfers)
    precondition(transfers.transfers.map(\.tick) == [72_000], "\(transfers.transfers)")
    print("CONSOLE_ROWS_OK lines from rows, the MCU alone's waiting one included")
  }
}
