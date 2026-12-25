// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The newest lines of one console, at most as many as the window keeps.
struct ConsoleWindow: Sendable {
  static let limit = 512
  private var storage = [String]()
  private(set) var total = 0

  mutating func append(_ line: String) {
    if storage.count < Self.limit {
      storage.append(line)
    } else {
      storage[total % Self.limit] = line
    }
    total += 1
  }

  /// In order of time.
  var lines: [String] {
    guard total > Self.limit else { return storage }
    let start = total % Self.limit
    return Array(storage[start...]) + storage[..<start]
  }
}

/// What a console panel shows: the newest lines, the one that waits for its
/// end last.
struct ShownConsole {
  private(set) var lines = [String]()
  /// How many lines there have been, the waiting one included.
  private(set) var total = 0
  private var waits = false

  /// Add `ended` lines, the newest of `count`; `waiting` is the unfinished
  /// line after them, empty for none and nil for the one there was.
  mutating func append(_ ended: [String], of count: Int? = nil, waiting: String? = nil) {
    guard !ended.isEmpty || waiting != nil else { return }
    var kept: String?
    if waits {
      kept = lines.removeLast()
      total -= 1
    }
    // Lines that ended took the waiting one with them.
    let last = waiting ?? (ended.isEmpty ? kept : nil)
    waits = last?.isEmpty == false
    lines += ended
    total += count ?? ended.count
    if waits, let last {
      lines.append(last)
      total += 1
    }
    if lines.count > ConsoleWindow.limit { lines.removeFirst(lines.count - ConsoleWindow.limit) }
  }
}

/// The MCU's service terminal as an MCU alone sends it, byte by byte.
struct ByteTerminal {
  /// The bytes after which a line is taken as ended.
  private static let longest = 4096
  private var bytes = [UInt8]()

  /// The line that has not ended.
  var waiting: String {
    var line = bytes[...]
    while line.last == 13 || line.last == 10 { line = line.dropLast() }
    return String(decoding: line, as: UTF8.self)
  }

  mutating func take(_ byte: UInt8, into ended: inout ConsoleWindow) {
    bytes.append(byte)
    if byte == 10 || bytes.count >= Self.longest {
      ended.append(waiting)
      bytes = []
    }
  }
}

/// What a run has told since the window was last handed something: finished
/// values, and nil for what has not changed.
struct RunUpdate: Sendable {
  var pose: sweepersim_pose_v1?
  var trail: [CGPoint]?
  var linux = ConsoleWindow()
  var mcu = ConsoleWindow()
  /// The line of the MCU alone that waits for its end, a prompt for one, empty
  /// where none does; nil while it has not changed.
  var mcuWaiting: String?
  var beams: [Beam]?
  /// The beams are the turn an MCU alone shows at a standstill.
  var previewScan = false
  var scanner: ScannerState?
  var led: Double?
  /// The panel keys' marks: the key, and whether it was taken or is down.
  var keys = [(id: String, taken: Bool)]()
  /// The run was paused.
  var paused = false
  var map: RobotMapModel?
  /// MCU transfers, while the run is traced and on an MCU alone.
  var transfers = [TraceLibrary.Row]()
  /// The span of MCU ticks in which transfers were lost.
  var transfersLost: (from: UInt64, to: UInt64)?
  var physics = [PhysicsV1]()
  /// Physics samples that were lost.
  var samplesLost = 0
  /// Rows of everything else told that were lost, the engine's own included.
  var eventsLost = 0
  var progress: sweepersim_progress_v1?
  var bench: BenchState?
  /// The last of the run, with where it then stood.
  var ended: Result<SessionReply, Error>?
  /// Why reading failed.
  var failure: String?
}

/// Makes a run's rows into what the window draws. It belongs to the run's
/// reading thread.
struct RunTranslation {
  /// Which of the app's runs this is, in the views' samples.
  let run: UInt32
  private var signals = [String](), channels = [String]()
  private var nameCursor: UInt64 = 0, poseCursor: UInt64 = 0, signalCursor: UInt64 = 0, markCursor: UInt64 = 0
  private var pinCursor: UInt64 = 0, consoleCursor: UInt64 = 0, physicsCursor: UInt64 = 0
  private var trailRevision: UInt64 = 0, truthRevision: UInt64 = 0, liveRevision: UInt64 = 0
  private var scanRevision: UInt64 = 0, mapRevision: UInt64 = 0, pathRevision: UInt64 = 0
  private var progressRevision: UInt64 = 0, mcuRevision: UInt64 = 0, registerRevision: UInt64 = 0
  private var skinRevision: UInt64 = 0

  private var nameRows = [sweepersim_name_v1](repeating: .init(), count: 64)
  private var poseRows = [sweepersim_pose_v1](repeating: .init(), count: 256)
  private var trailRows = [sweepersim_point_v1](repeating: .init(), count: Int(SWEEPERSIM_TRAIL_POINTS))
  private var signalRows = [sweepersim_signal_v1](repeating: .init(), count: 256)
  private var markRows = [sweepersim_mark_v1](repeating: .init(), count: 256)
  private var pinRows = [sweepersim_pin_v1](repeating: .init(), count: 4096)
  private var consoleRows = [sweepersim_console_v1](repeating: .init(), count: 256)
  private var physicsRows = [sweepersim_physics_v1](repeating: .init(), count: 1024)
  private var truthRows = [sweepersim_truth_v1](repeating: .init(), count: 1)
  private var liveRows = [sweepersim_live_v1](repeating: .init(), count: 1)
  private var scanRows = [sweepersim_ray_v1](repeating: .init(), count: Int(SWEEPERSIM_SCAN_RAYS))
  private var progressRows = [sweepersim_progress_v1](repeating: .init(), count: 1)
  private var mcuRows = [sweepersim_mcu_v1](repeating: .init(), count: 1)
  private var registerRows = [sweepersim_value_v1](repeating: .init(), count: Int(SWEEPERSIM_VALUES))
  private var mapBlock = [UInt8]()
  private var pathRows = [sweepersim_point_v1]()
  private var skinRows = [sweepersim_triangle_v1]()

  private var bench: BenchState?
  private var map = RobotMapModel()
  private var partial = [UInt32: [UInt8]]()
  /// Set for an MCU alone, whose terminal is put together from its pin rows.
  private var terminal: ByteTerminal?
  private var lidarOn: Bool?
  private var lidarRPM: Double?
  private var epoch: UInt32 = 0, sequence: UInt64 = 0
  private var lastTick: UInt64 = 0

  init(run: UInt32, byteTerminal: Bool = false) {
    self.run = run
    terminal = byteTerminal ? ByteTerminal() : nil
  }

  /// The states that change faster than the window is told, into `snapshots`.
  mutating func refresh(_ session: EngineSession, into snapshots: Snapshots, _ update: inout RunUpdate) throws {
    if let row = try session.latest(SWEEPERSIM_READ_TRUTH, &truthRevision, &truthRows)?.first {
      snapshots.tell(truth: BrushTruth(row, run: run))
    }
    if let row = try session.latest(SWEEPERSIM_READ_LIVE, &liveRevision, &liveRows)?.first {
      snapshots.tell(live: RobotLiveV1(row, run: run))
    }
    if snapshots.wantsSkin {
      if skinRows.isEmpty { skinRows = Array(repeating: .init(), count: Int(SWEEPERSIM_TRIANGLES)) }
      if let rows = try session.latest(SWEEPERSIM_READ_SOFT_SKIN, &skinRevision, &skinRows) {
        // A triangle is ten floats: its kind and its corners.
        snapshots.tell(skin: rows.withUnsafeBytes { Array($0.bindMemory(to: Float.self)) })
      }
    }
  }

  /// Everything the run has told since the last call, but for what `refresh`
  /// takes.
  mutating func collect(_ session: EngineSession, into snapshots: Snapshots, _ update: inout RunUpdate) throws {
    try collectPoses(session, &update)
    try collectPhysics(session, snapshots, &update)
    var signalled = [sweepersim_signal_v1]()
    update.eventsLost += try session.history(SWEEPERSIM_READ_SIGNALS, &signalCursor, &signalRows) { signalled += $0 }
    var marked = [sweepersim_mark_v1]()
    update.eventsLost += try session.history(SWEEPERSIM_READ_MARKS, &markCursor, &markRows) { marked += $0 }
    var pins = [sweepersim_pin_v1]()
    let pinsLost = try session.history(SWEEPERSIM_READ_PINS, &pinCursor, &pinRows) { pins += $0 }
    var lines = [sweepersim_console_v1]()
    update.eventsLost += try session.history(SWEEPERSIM_READ_CONSOLE, &consoleCursor, &consoleRows) { lines += $0 }
    // The names come after the rows whose ids they hold.
    var named = [sweepersim_name_v1]()
    _ = try session.history(SWEEPERSIM_READ_NAMES, &nameCursor, &nameRows) { named += $0 }
    take(names: named[...])
    take(signals: signalled, &update)
    take(marks: marked, &update)
    update.eventsLost += pinsLost
    take(pins: pins, lost: pinsLost, &update)
    take(console: lines, &update)
    try collectStates(session, snapshots, &update)
  }

  mutating func take(names rows: ArraySlice<sweepersim_name_v1>) {
    for row in rows {
      let name = rowText(row.name)
      if row.list == SWEEPERSIM_SIGNAL_NAMES { signals.append(name) } else { channels.append(name) }
    }
  }

  private mutating func collectPoses(_ session: EngineSession, _ update: inout RunUpdate) throws {
    var newest: sweepersim_pose_v1?
    // Only the newest pose is shown: the ones before it are not missed.
    _ = try session.history(SWEEPERSIM_READ_POSES, &poseCursor, &poseRows) { newest = $0.last }
    update.pose = newest
    if let rows = try session.latest(SWEEPERSIM_READ_TRAIL, &trailRevision, &trailRows) {
      update.trail = rows.map { CGPoint(x: $0.x, y: $0.y) }
    }
  }

  private mutating func collectPhysics(_ session: EngineSession, _ snapshots: Snapshots, _ update: inout RunUpdate)
    throws
  {
    var samples = [PhysicsV1]()
    update.samplesLost += try session.history(SWEEPERSIM_READ_PHYSICS, &physicsCursor, &physicsRows) { rows in
      for row in rows {
        // Steps counted anew are another world's.
        if row.sequence <= sequence { epoch += 1 }
        sequence = row.sequence
        samples.append(PhysicsV1(row, run: run, epoch: epoch))
      }
    }
    if let last = samples.last { snapshots.tell(physics: last) }
    update.physics = samples
  }

  private mutating func take(signals rows: [sweepersim_signal_v1], _ update: inout RunUpdate) {
    for row in rows where Int(row.signal) < signals.count {
      let name = signals[Int(row.signal)]
      if name.hasSuffix("led.pwm_pct") {
        update.led = row.value
      } else if name == "lidar.data" {
        lidarOn = row.value != 0
        update.scanner = row.value == 0 ? .stopped : lidarRPM.map { .turning(rpm: $0) }
      } else if name == "lidar.rpm" {
        lidarRPM = row.value
        if lidarOn != false { update.scanner = .turning(rpm: row.value) }
      }
    }
  }

  func take(marks rows: [sweepersim_mark_v1], _ update: inout RunUpdate) {
    for row in rows {
      switch row.kind {
      case SWEEPERSIM_MARK_KEY where Int(row.id) < channels.count:
        update.keys.append((channels[Int(row.id)], row.value != 0))
      case SWEEPERSIM_MARK_PAUSED: update.paused = true
      case SWEEPERSIM_MARK_LOSS: update.eventsLost += Int(row.value)
      default: break
      }
    }
  }

  /// The analyzer's channel of the pin channel `name`, which is `slot.pin` or
  /// the pin alone.
  static func channel(_ name: String) -> Channel? {
    let pins: [(String, Channel)] = [
      ("usart1.tx", .console), ("usart2.tx", .tx), ("usart2.rx", .rx), ("spi2", .spi), ("imu.drdy", .drdy),
      ("encoder.left", .left), ("encoder.right", .right), ("panel.keys", .keys), ("bumpers", .bumper),
      ("uart0.tx", .uart0Tx), ("uart0.rx", .uart0Rx), ("scanner", .scanner),
    ]
    return pins.first { name == $0.0 || name.hasSuffix("." + $0.0) }?.1
  }

  mutating func take(pins rows: [sweepersim_pin_v1], lost: Int, _ update: inout RunUpdate) {
    let named = channels.map { Self.channel($0) }
    update.transfers = rows.compactMap { row in
      guard Int(row.channel) < named.count, let channel = named[Int(row.channel)] else { return nil }
      if channel == .console, terminal != nil {
        terminal!.take(UInt8(truncatingIfNeeded: row.value), into: &update.mcu)
        update.mcuWaiting = terminal!.waiting
      }
      return TraceLibrary.Row(tick: row.tick, channel: UInt64(channel.rawValue), a: UInt64(row.value), b: UInt64(row.reply))
    }
    if lost > 0, let first = rows.first { update.transfersLost = (lastTick, first.tick) }
    if let last = rows.last { lastTick = last.tick }
  }

  mutating func take(console rows: [sweepersim_console_v1], _ update: inout RunUpdate) {
    // An MCU alone has told these lines byte by byte.
    guard terminal == nil else { return }
    for row in rows {
      var line = partial[row.channel] ?? []
      withUnsafeBytes(of: row.bytes) { line += $0.prefix(Int(row.length)) }
      guard row.ends != 0 else {
        partial[row.channel] = line
        continue
      }
      partial[row.channel] = nil
      while line.last == 13 || line.last == 10 { line.removeLast() }
      let name = Int(row.channel) < channels.count ? channels[Int(row.channel)] : ""
      let text = String(decoding: line, as: UTF8.self)
      // The motion processor's own console has its panel.
      if name.hasSuffix("usart1.tx") { update.mcu.append(text) } else { update.linux.append(text) }
    }
  }

  private mutating func collectStates(_ session: EngineSession, _ snapshots: Snapshots, _ update: inout RunUpdate)
    throws
  {
    if let rows = try session.latest(SWEEPERSIM_READ_SCAN, &scanRevision, &scanRows) {
      update.beams = rows.map {
        Beam(
          tick: mcuTicks(ns: $0.ns), bin: Int($0.bin), ox: $0.from.0, oy: $0.from.1, x: $0.to.0, y: $0.to.1,
          distance: $0.metres)
      }
      update.previewScan = rows.first?.preview == 1
    }
    var mapChanged = false
    if mapBlock.isEmpty { mapBlock = Array(repeating: 0, count: Int(SWEEPERSIM_MAP_BYTES)) }
    if let block = try session.latest(SWEEPERSIM_READ_ROBOT_MAP, &mapRevision, &mapBlock) {
      map.take(block: Array(block))
      mapChanged = true
    }
    if pathRows.isEmpty { pathRows = Array(repeating: .init(), count: Int(SWEEPERSIM_PATH_POINTS)) }
    if let points = try session.latest(SWEEPERSIM_READ_ROBOT_PATH, &pathRevision, &pathRows) {
      map.take(path: Array(points))
      mapChanged = true
    }
    if mapChanged { update.map = map }
    update.progress = try session.latest(SWEEPERSIM_READ_PROGRESS, &progressRevision, &progressRows)?.first

    var told = false
    if let row = try session.latest(SWEEPERSIM_READ_MCU, &mcuRevision, &mcuRows)?.first {
      if bench == nil { bench = BenchState(row: row) } else { bench?.row = row }
      told = true
    }
    if bench != nil,
      let rows = try session.latest(SWEEPERSIM_READ_REGISTERS, &registerRevision, &registerRows)
    {
      bench?.registers = Dictionary(rows.map { (rowText($0.name), $0.value) }) { _, last in last }
      told = true
    }
    if told { update.bench = bench }
  }
}

/// The one thread that waits for a run and reads it. It hands the window a
/// finished update and takes the next one only when that is shown, so a slow
/// window costs it rows and never holds the run.
struct RunReader {
  /// The window is handed something at most this often, in seconds, but for
  /// what a command leaves, and the states a frame draws are read this often.
  static let interval = 0.05, frame = 0.008

  let session: EngineSession
  let snapshots: Snapshots
  var translation: RunTranslation

  /// Read until the run ends, then ask `end` how it did; `show` runs on the
  /// main actor.
  mutating func read(
    end: () -> Result<SessionReply, Error>, show: @escaping @MainActor @Sendable (RunUpdate) -> Void
  ) {
    let shown = DispatchSemaphore(value: 0)
    func hand(_ update: RunUpdate) {
      DispatchQueue.main.async {
        MainActor.assumeIsolated { show(update) }
        shown.signal()
      }
      shown.wait()
    }
    var news: UInt64 = 0, handed = 0.0, owed = false
    var update = RunUpdate()
    do {
      var running = true
      while running {
        if owed {
          Thread.sleep(forTimeInterval: Self.frame)
        } else {
          running = try session.wait(&news)
        }
        try translation.refresh(session, into: snapshots, &update)
        let now = ProcessInfo.processInfo.systemUptime
        owed = running && !snapshots.takeHurry() && now - handed < Self.interval
        guard running, !owed else { continue }
        try translation.collect(session, into: snapshots, &update)
        hand(update)
        update = RunUpdate()
        handed = now
      }
    } catch {
      update.failure = error.localizedDescription
    }
    // What the run told last, kept by the engine when it stopped.
    update.ended = end()
    do {
      try translation.refresh(session, into: snapshots, &update)
      try translation.collect(session, into: snapshots, &update)
    } catch {
      update.failure = update.failure ?? error.localizedDescription
    }
    hand(update)
  }
}
