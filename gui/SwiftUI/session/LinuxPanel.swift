// SPDX-License-Identifier: Apache-2.0
import AppKit
import Observation
import SwiftUI

/// What the board last said about the scanner's turntable.
enum ScannerState: Equatable {
  case stopped
  case turning(rpm: Double)
}

/// Borrowed view-stream.h buffers, valid until the next decode on the same
/// handle. The reader copies display values under the output lock. Only the
/// latest sweep and trail are materialized at drain time.
private struct LiveText {
  var pointer: UnsafePointer<UInt8>?
  var count: UInt32 = 0, reserved: UInt32 = 0
  var string: String { String(decoding: UnsafeBufferPointer(start: pointer, count: Int(count)), as: UTF8.self) }
}
private struct LiveField {
  var key: LiveText
  var value: LiveText
}
private struct LiveLine {
  var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), kind: UInt32 = 0, flags: UInt32 = 0
  var fieldCount: UInt32 = 0, eventCount: UInt32 = 0, beamCount: UInt32 = 0, pointCount: UInt32 = 0
  var brush: UInt32 = 0, paused: UInt32 = 0
  var rays: UInt64 = 0, step: UInt64 = 0
  var x = 0.0, y = 0.0, yaw = 0.0, seconds = 0.0, rpm = 0.0, ledPct = 0.0, speed = 0.0, syncGapMs = 0.0
  var text = LiveText()
  var fields: UnsafePointer<LiveField>?
  var events: UnsafePointer<TraceLibrary.Row>?
  var beams: UnsafePointer<LiveRay>?
  var points: UnsafePointer<CGPoint>?
  var values: [String:String] {
    var values = [String:String]()
    for field in UnsafeBufferPointer(start: fields, count: Int(fieldCount)) {
      values[field.key.string] = field.value.string
    }
    return values
  }
  func has(_ bits: UInt32) -> Bool { flags & bits != 0 }
}
struct LiveRay {
  var tick: UInt64, bin: UInt32, reserved: UInt32
  var ox, oy, x, y, distance: Double
}

// MARK: - The robot's own map

// The engine prints the OEM application's map as `ROBOT_MAP_*` lines; their
// exact format is documented at `RobotMap` in crates/engine/src/s50_board/map_publish.rs.

/// The robot's occupancy grid, cropped to the box of its known cells.
struct RobotMapGrid: Equatable, Sendable {
  /// The application's grid is `size` × `size` cells of `cellMM` millimetres.
  static let size = 1024
  static let cellMM = 50.0
  static let unknown: UInt8 = 0, wall: UInt8 = 1, free: UInt8 = 2, other: UInt8 = 3

  /// Virtual seconds.
  var t: Double
  /// The box: columns `x ..< x + width`, rows `y ..< y + height` of the grid.
  var x, y, width, height: Int
  /// One class per cell, row by row from row `y` up, each row from column `x`.
  var cells: [UInt8]
  var walls, free: Int

  /// Map-frame millimetres of the box's corner nearest the frame's origin.
  var cornerMM: SIMD2<Double> {
    SIMD2(Double(x - Self.size / 2) * Self.cellMM, Double(y - Self.size / 2) * Self.cellMM)
  }
  /// Map-frame millimetres of the centre of cell `(column, row)` of the box.
  func centreMM(_ column: Int, _ row: Int) -> SIMD2<Double> {
    cornerMM + SIMD2(Double(column) + 0.5, Double(row) + 0.5) * Self.cellMM
  }
  /// The cells of the box (`u` across, `v` up) in map-frame millimetres.
  var cellTransform: CGAffineTransform {
    CGAffineTransform(
      a: Self.cellMM, b: 0, c: 0, d: Self.cellMM, tx: cornerMM.x, ty: cornerMM.y)
  }
}

/// The robot's division of its map into rooms (`ROBOT_MAP_ROOMS`), the
/// numbers its application gave them, cropped to their own box.
struct RobotMapRooms: Equatable, Sendable {
  struct Label: Equatable, Sendable {
    var id: Int
    /// A cell of the room near its middle, in the box.
    var column, row, cells: Int
  }
  /// The box in the grid: columns `x ..< x + width`, rows `y ..< y + height`.
  var x, y, width, height: Int
  /// The room number per cell (0: none), laid out like the grid's.
  var cells: [UInt8]
  var labels: [Label]

  /// The room of the grid's cell `(column, row)`, 0 if none.
  func room(column: Int, row: Int) -> Int {
    let c = column - x, r = row - y
    guard c >= 0, r >= 0, c < width, r < height else { return 0 }
    return Int(cells[r * width + c])
  }
  /// Map-frame millimetres of a label's cell centre.
  func centreMM(_ label: Label) -> SIMD2<Double> {
    SIMD2(
      Double(x + label.column - RobotMapGrid.size / 2) + 0.5,
      Double(y + label.row - RobotMapGrid.size / 2) + 0.5) * RobotMapGrid.cellMM
  }
}

/// The pose the robot's application believes, in its own map frame.
struct RobotMapPose: Equatable, Sendable {
  var t: Double
  var valid: Bool
  /// Millimetres and radians.
  var x, y, yaw: Double
  var pathCount: Int
}

enum RobotMapStatus: Equatable, Sendable {
  /// Read, with known cells.
  case ok
  /// Read, but nothing mapped yet.
  case empty
  /// The robot's application has not made its map yet.
  case none
  /// The map could not be read; `reason` is the engine's word.
  case unreadable(reason: String)
}

/// Render the rigid map-to-scene transform reported by the shared runtime.
struct RobotMapFit: Equatable, Sendable {
  var rotation: Double
  var translation: SIMD2<Double>
  /// Root mean square and largest distance, metres, between a true position
  /// and its believed one carried through the fit.
  var rms, peak: Double
  var pairs: Int

  /// Scene metres of a map-frame point in millimetres.
  func scene(_ mm: SIMD2<Double>) -> SIMD2<Double> {
    let c = cos(rotation), s = sin(rotation)
    let m = mm / 1000
    return SIMD2(c * m.x - s * m.y, s * m.x + c * m.y) + translation
  }
  /// Map-frame millimetres to scene metres.
  var transform: CGAffineTransform {
    let c = cos(rotation) / 1000, s = sin(rotation) / 1000
    return CGAffineTransform(a: c, b: s, c: -s, d: c, tx: translation.x, ty: translation.y)
  }

}

/// What the robot's application believes about its map, as the run's
/// `ROBOT_MAP_*` lines tell it.
struct RobotMapModel: Equatable, Sendable {
  // Denominator shown while the runtime is waiting for enough pose pairs.
  static let minimumPairs = 5

  var status: RobotMapStatus?
  var grid: RobotMapGrid?
  /// Increases with every new grid, for caches of its picture.
  var gridRevision = 0
  /// Only while the application has divided the map.
  var rooms: RobotMapRooms?
  var roomsRevision = 0
  var pose: RobotMapPose?
  /// The believed path, map-frame millimetres.
  var path = [SIMD2<Double>]()
  /// A path line was missed: the path shown is incomplete until it is sent whole.
  var pathGap = false
  var pairCount = 0
  var fit: RobotMapFit?
  /// Virtual seconds of the newest line.
  var time: Double?
}

/// When the MCU's transfers were not being recorded in a run, on the MCU
/// clock. A view draws these spans as unknown, never as silence.
struct TraceGaps: Equatable, Sendable {
  struct Gap: Equatable, Sendable {
    /// Recording stopped here.
    var from: UInt64
    /// And started again here; nil while it is still off.
    var to: UInt64?
  }
  private(set) var gaps = [Gap]()
  var isEmpty: Bool { gaps.isEmpty }

  mutating func stop(at tick: UInt64) {
    guard gaps.last.map({ $0.to != nil }) ?? true else { return }
    gaps.append(Gap(from: max(tick, gaps.last?.to ?? 0)))
  }
  mutating func start(at tick: UInt64) {
    guard let last = gaps.last, last.to == nil else { return }
    gaps[gaps.count - 1].to = max(tick, last.from)
  }
  /// Whether anything between `older` and `newer` went unrecorded.
  func interrupts(_ older: UInt64, _ newer: UInt64) -> Bool {
    gaps.contains { $0.from < newer && ($0.to.map { $0 > older } ?? true) }
  }
  /// The spans that began at or after `older` and before `newer`, newest first.
  func begun(from older: UInt64, before newer: UInt64) -> [Gap] {
    gaps.filter { $0.from >= older && $0.from < newer }.reversed()
  }

  /// The views that draw MCU transfers, and whether one is on screen: the MCU
  /// Focus screen, or the Simulation screen's analyzer on any tab but Physics.
  static func wanted(focusScreen: Bool, simulationScreen: Bool, analyzerShown: Bool, physicsTab: Bool) -> Bool {
    focusScreen || (simulationScreen && analyzerShown && !physicsTab)
  }
}

/// Incremental framing keeps UTF-8 sequences intact across arbitrary pipe reads.
struct LinuxLineFramer {
  private var partial = Data()

  mutating func push(_ data: Data, emit: (String) -> Void) {
    var start = data.startIndex
    while start < data.endIndex, let end = data[start...].firstIndex(of: 10) {
      partial.append(contentsOf: data[start..<end])
      if partial.last == 13 { partial.removeLast() }
      emit(String(decoding: partial, as: UTF8.self))
      partial.removeAll(keepingCapacity: true)
      start = data.index(after: end)
    }
    partial.append(contentsOf: data[start...])
  }

  mutating func finish(emit: (String) -> Void) {
    guard !partial.isEmpty else { return }
    emit(String(decoding: partial, as: UTF8.self))
    partial.removeAll()
  }
}

/// Rendering budget, shared with the native trail.
enum LinuxTrail { static let limit = 16_384 }

/// One producer owns the pipe and archive. The main actor only swaps out
/// completed batches; a slow SwiftUI layout never suspends the pipe reader.
final class LinuxOutput: @unchecked Sendable {
  static let consoleLimit = 512
  private let trace: TraceLibrary
  private let stream: OpaquePointer
  private var latest = LiveLine()
  init(trace: TraceLibrary) { self.trace = trace; stream = trace.streamCreate(0) }
  deinit { trace.streamFree(stream) }

  struct ConsoleWindow {
    private var storage = [String]()
    private(set) var total = 0

    mutating func append(_ line: String) {
      if storage.count < LinuxOutput.consoleLimit {
        storage.append(line)
      } else {
        storage[total % LinuxOutput.consoleLimit] = line
      }
      total += 1
    }

    // Materialize chronological order only once per drain, outside the lock.
    var lines: [String] {
      guard total > LinuxOutput.consoleLimit else { return storage }
      let start = total % LinuxOutput.consoleLimit
      return Array(storage[start...]) + storage[..<start]
    }
  }

  struct Batch {
    var linux = ConsoleWindow()
    var mcu = ConsoleWindow()
    var core: [String: String]?
    var speed: Double?, gap: Double?, lagging: Bool?
    var engineError: String?
    var pose: PoseRow?
    var beamsChanged = false
    var trail: [CGPoint]?
    var beams = [Beam]()
    var scanner: ScannerState?
    /// MCU transfers since the last drain, while the run is traced.
    var events = [TraceLibrary.Row]()
    var brushRequests = [BrushRequest]()
    var led: Double?
    /// Clock and map events in AP output order.
    var sharedMap = [ViewMapInput]()
    var finished = false
    var failure: String?
  }

  private let lock = NSLock()
  private var pending = Batch()
  func take() -> Batch {
    lock.lock()
    defer { lock.unlock() }
    var result = pending
    if result.beamsChanged {
      result.beams = UnsafeBufferPointer(start: latest.beams, count: Int(latest.beamCount)).map(Beam.init)
    }
    pending = Batch()
    return result
  }

  /// Hold what the run has told in rows since the last call.
  func receive(pose: PoseRow?, trail: [CGPoint]?) {
    update { batch in
      if let pose { batch.pose = pose }
      if let trail { batch.trail = trail }
    }
  }

  private func update(_ body: (inout Batch) -> Void) {
    lock.lock()
    defer { lock.unlock() }
    body(&pending)
  }

  func read(_ input: FileHandle, archive: TraceArchive) {
    // Take whatever has arrived. FileHandle.read(upToCount:) waits on a pipe
    // until the whole buffer has filled, which holds the display back by
    // seconds when the run produces little output.
    var buffer = [UInt8](repeating: 0, count: 64 * 1024)
    read(archive: archive) {
      while true {
        let count = buffer.withUnsafeMutableBytes {
          Darwin.read(input.fileDescriptor, $0.baseAddress, $0.count)
        }
        if count < 0 {
          if errno == EINTR { continue }
          throw POSIXError(POSIXErrorCode(rawValue: errno) ?? .EIO)
        }
        return count == 0 ? nil : Data(buffer[..<count])
      }
    }
    do { try input.close() } catch {
      update { $0.failure = $0.failure ?? error.localizedDescription }
    }
  }

  /// Archive and interpret what `next` gives, until it gives nil, then archive
  /// the line `last` has, if any. A text that cannot be kept is still read to
  /// its end, or the run would wait for ever.
  func read(archive: TraceArchive, next: () throws -> Data?, last: () -> String? = { nil }) {
    var framer = LinuxLineFramer()
    var failure: String?
    do {
      while let data = try next() {
        // Archive the exact output bytes before any UI filtering.
        if failure == nil {
          do { try archive.write(contentsOf: data) } catch {
            failure = error.localizedDescription
            update { $0.failure = failure }
          }
        }
        framer.push(data, emit: consume)
      }
      framer.finish(emit: consume)
    } catch {
      failure = error.localizedDescription
    }
    if let line = last() {
      do { try archive.write(contentsOf: Data((line + "\n").utf8)) } catch {
        failure = failure ?? error.localizedDescription
      }
    }
    do { try archive.close() } catch {
      failure = [failure, error.localizedDescription].compactMap { $0 }.joined(separator: "; ")
    }
    update { batch in
      if let failure { batch.failure = failure }
      batch.finished = true
    }
  }

  /// All line interpretation belongs to the bundled Rust view. Only owned
  /// strings and typed values cross the queue. Clock and map calls still occur
  /// exactly once on the main actor and in the original AP publication order.
  func consume(_ line: String) {
    var utf8 = line
    update { batch in
      let code = utf8.withUTF8 { bytes in
        trace.streamLine(stream, bytes.baseAddress, UInt32(bytes.count), &latest)
      }
      guard code == 0, latest.abi == 1 else {
        batch.failure = L.errorLiveStream
        return
      }
      let v = latest
      if v.has(1) { batch.linux.append(line) }
      if v.has(2) { batch.sharedMap.append(.clock(line)) }
      if v.has(4) {
        batch.sharedMap.append(.map(line, v.seconds,
          grid: v.has(2048), pose: v.has(4096), status: v.has(8192),
          pathCount: v.has(16384) ? Int(exactly: v.step) : nil, reason: v.values["reason"]))
      }
      if v.has(8) { batch.beamsChanged = true }
      if v.has(32) { batch.scanner = .turning(rpm: v.rpm) }
      if v.has(64) { batch.scanner = .stopped }
      if v.has(128) { batch.led = v.ledPct }
      switch v.kind {
      case 2: batch.mcu.append(v.text.string)
      case 3:
        batch.core = v.values
        batch.speed = v.has(256) ? v.speed : nil
        batch.gap = v.has(512) ? v.syncGapMs : nil
        batch.lagging = v.has(512) ? v.has(1024) : nil
      case 7, 8:
        batch.events.append(contentsOf: UnsafeBufferPointer(start: v.events, count: Int(v.eventCount)))
      case 13:
        if let request = BrushRequest(rawValue: v.brush) { batch.brushRequests.append(request) }
      case 16:
        if batch.engineError == nil { batch.engineError = v.text.string }
      default: break
      }
    }
  }
}

/// A run as the main thread holds it. The session itself belongs to the run's
/// threads: the main thread never touches it, nor waits for it.
private final class SessionLink: @unchecked Sendable {
  /// Set and dropped on the control queue only.
  var session: EngineSession?
  /// Why a command the run started with failed. The control queue's too.
  var failure: String?
}

@MainActor @Observable
final class LinuxRun {
  /// The robot and its processors, as the session screen left them.
  private(set) var setup: SessionSetup
  let bundled: BundledImages
  var robot: RobotChoice { setup.robot }
  var hasBoard: Bool { !setup.usesFirmware }
  var hasLinux: Bool { hasBoard && setup.effectiveAP == .emulated }
  /// The STM32 alone, driven one command at a time.
  var isBench: Bool { setup.isBench }
  var localMCU: Bool { hasBoard && setup.effectiveMCU == .library }
  var mcuFile: String? {
    guard hasBoard else { return nil }
    return setup.file(localMCU ? .mcuLibrary : .mcuImage, bundled)?.lastPathComponent
  }
  var modelName: String { robot.value }
  /// The drawn figures of the chosen robot, taken when it is chosen and again
  /// for every session.
  private(set) var geometry: Result<RobotGeometry, Error>
  /// Counts those readings, so that what was built from one is built again.
  private(set) var robotReadings = 0
  private func readRobot() {
    geometry = RobotCatalog.geometry(of: modelName)
    robotReadings += 1
    brushes.controls = (try? geometry.get()).map(BrushControls.init)
  }
  /// A description of the user's own may have changed since it was read. Read
  /// it again, off the thread that draws, before a session starts with it.
  func rereadOwnRobot() async {
    guard let file = robot.file else { return }
    await Task.detached { _ = try? RobotCatalog.reread(file) }.value
  }
  /// Take the choices for the next session. A running one keeps its own.
  func apply(_ next: SessionSetup) {
    guard !running, setup != next else { return }
    let robotChanged = robot != next.robot
    // A stopped bench's last state belongs to the choices it ran with.
    if robotChanged || bench != nil { clear() }
    setup = next
    if robotChanged { readRobot() }
  }
  private(set) var log = [String]()
  private(set) var mcuLog = [String]()   // "STM32 " prefixed lines from the run
  private(set) var rawOutputURL: URL?
  private(set) var logRevision = 0
  private(set) var mcuLogRevision = 0
  private(set) var counters = [String: String]()
  private(set) var phase = L.phaseReady
  private(set) var running = false
  private(set) var paused = false {
    didSet { if paused != oldValue { effectiveSpeed = nil } }
  }
  private(set) var effectiveSpeed: Double?
  /// The speed the label shows: the one reached when it falls short of the one
  /// asked for. Less than a twentieth short is the measure's own error.
  var shownSpeed: Double? {
    let asked = isBenchRun ? benchSpeed : 1
    // No speed asked for: as fast as it goes.
    return effectiveSpeed.map { asked > 0 && $0 >= asked * 0.95 ? asked : $0 }
  }
  private(set) var syncLagging: Bool?
  private(set) var syncGapMs: Double?

  /// Why the engine refused or ended the run, from its error line (for
  /// instance a start pose inside an obstacle of the scene's mesh), or why
  /// the app could not start it; nil otherwise. The window shows it.
  var failure: String?

  /// Where the robot truly is. nil when no run has reported it.
  private(set) var livePose: (x: Double, y: Double, yaw: Double)? {
    didSet { if hasPose != (livePose != nil) { hasPose = livePose != nil } }
  }
  /// Whether there is a pose, for a view that does not show where.
  private(set) var hasPose = false
  /// Trail of positions for explore mode track display.
  private(set) var poseTrail = [CGPoint]()
  private(set) var scanBeams = [Beam]() {
    didSet { if scanBeamCount != scanBeams.count { scanBeamCount = scanBeams.count } }
  }
  private(set) var scanBeamCount = 0
  /// Nil until the board reports its scanner; a run without Linux never does.
  private(set) var scanner: ScannerState?
  /// Ask the robot's own MCU, the one that runs in step with Linux, for every
  /// byte on USART1 and USART2, every SPI2 exchange, the IMU's data-ready line
  /// and the wheel encoder edges. Off, the run sends none of it. It follows
  /// `viewNeedsTrace` and `recordMCU`.
  var traceMCU = false {
    didSet {
      guard traceMCU != oldValue, boardRun, commandable else { return }
      if traceMCU { traceGaps.start(at: mcuNow) } else { traceGaps.stop(at: mcuNow) }
      send(.trace(traceMCU))
    }
  }
  /// Set by the window while a view that draws the MCU's transfers is on screen.
  var viewNeedsTrace = false {
    didSet { traceMCU = viewNeedsTrace || recordMCU }
  }
  /// The user's own request to record, whatever is on screen.
  var recordMCU = false {
    didSet { traceMCU = viewNeedsTrace || recordMCU }
  }
  /// The spans of this run that were not recorded.
  private(set) var traceGaps = TraceGaps()
  private var mcuNow: UInt64 { max(physics.latest?.ticks ?? 0, recording.all.last?.tick ?? 0) }
  /// The traced transfers of this run, newest two million at most. Reading them
  /// makes the reader follow the recording as it grows.
  var mcuRecording: Recording {
    _ = mcuTransfers
    return recording
  }
  @ObservationIgnored private var recording: Recording
  /// The IMU reads so far, zero unless the run was recorded throughout. Reading
  /// it follows nothing: it is for a view that the live sample rebuilds.
  var imuReads: Int { traceGaps.isEmpty ? recording.count(.drdy) : 0 }
  init(trace: TraceLibrary? = TraceLibrary.bundled, bundled: BundledImages = BundledImages(bundle: .main)) {
    recording = LinuxRun.emptyRecording(trace)
    self.bundled = bundled
    let process = ProcessInfo.processInfo
    let choice = RobotCatalog.modelChoice(
      arguments: process.arguments, environment: process.environment["SWEEPERSIM_ROBOT"])
    let first = SessionSetup(robot: .resolve(choice), bundled: bundled)
    setup = first
    geometry = RobotCatalog.geometry(of: first.robot.value)
  }
  /// Transfers received so far; changes whenever `mcuRecording` grew.
  private(set) var mcuTransfers = 0

  private static func emptyRecording(_ trace: TraceLibrary?) -> Recording {
    let recording = Recording(api: trace)
    recording.limit = 2_000_000
    recording.wide = true
    return recording
  }
  /// The robot's own map, as its application believes it (`ROBOT_MAP_*`).
  private(set) var robotMap = RobotMapModel() {
    didSet { robotMapRevision += 1 }
  }
  /// The scene also needs pose, fit and path-only changes, including a new run.
  private(set) var robotMapRevision = 0
  /// How often the board publishes the robot's map, in virtual seconds; nil
  /// turns it off. Asked before the first tick.
  var robotMapPeriod: Double? = 2 {
    didSet {
      guard robotMapPeriod != oldValue, boardRun, hasLinux, commandable else { return }
      send(.robotMap(robotMapPeriod))
    }
  }

  /// Most-recent TIM2 CH3 LED PWM percentage reported by this run's MCU.
  /// Nil until the first LED_PWM line is received. On the bench it is the MCU's own register.
  private(set) var liveLedPwmPct: Double?

  private var stopping = false
  /// The simulation runs on its own threads inside this process.
  @ObservationIgnored private var link: SessionLink?
  /// Where the engine is told and asked things, one at a time and in order.
  @ObservationIgnored private let control = DispatchQueue(label: "sweepersim.control", qos: .userInitiated)
  /// How the run ended, once its text has.
  @ObservationIgnored private var ended: Result<SessionReply, Error>?
  /// The engine's own true state for the run in progress; nil without one.
  /// Not published: the scene view reads it by itself, at its own rate.
  private(set) var truth: TruthReader?
  private(set) var physicsReader: PhysicsReader?
  let physics = PhysicsHistory()
  let robotLive = RobotLive()
  let brushes = BrushLayer()
  /// Only the Linux board has a serial console to type into.
  private var boardRun = false

  func clear() {
    log = []
    mcuLog = []
    logRevision = 0
    mcuLogRevision = 0
    if !running {
      rawOutputURL = nil
      ended = nil
    }
    counters = [:]
    syncLagging = nil
    syncGapMs = nil
    effectiveSpeed = nil
    speedMeasure = nil
    phase = L.phaseReady
    failure = nil
    livePose = nil
    poseTrail = []
    scanBeams = []
    scanner = nil
    recording = LinuxRun.emptyRecording(recording.api)
    mcuTransfers = 0
    traceGaps = TraceGaps()
    physics.clear()
    brushes.clear()
    liveLedPwmPct = nil
    robotMap = RobotMapModel()
    bench = nil
    benchRequest = nil
    benchLines = 0
  }

  // MARK: MCU bench

  /// The MCU's whole state as the bench last answered; it stays after Stop.
  private(set) var bench: Snapshot?
  /// What a running bench is waiting for, if it runs until something.
  private(set) var benchUntil: BenchGoal?
  /// A run or a step is in flight.
  private(set) var benchBusy = false
  /// Emulated time per real time of a running bench, as far as the Mac keeps up.
  var benchSpeed = 1.0 {
    didSet {
      guard benchSpeed != oldValue, isBenchRun else { return }
      send(.pace(benchSpeed))
      speedMeasure = nil
      effectiveSpeed = nil
    }
  }
  private var benchRequest: (request: SessionRequest, library: URL)?
  private var benchPoll: Task<Void, Never>?
  /// The ticks a step is to bring the bench to.
  private var benchStepEnd: UInt64?
  /// Where the last measure of the speed began: wall seconds and ticks.
  private var speedMeasure: (wall: Double, ticks: UInt64)?
  private var benchLines = 0
  private var benchHouse = false
  private var isBenchRun = false
  private let awake = Awake()

  /// Cold start: the same request, from reset.
  func resetBench() {
    guard isBench, let inputs = benchRequest else { return }
    if isBenchRun { endBench(L.phaseStopped) }
    launch(inputs.request, library: inputs.library)
  }

  /// Run, or run until the next reply or IMU read. The bench pauses there.
  func runBench(until goal: BenchGoal? = nil) {
    // A paused bench with a step or its last run still in flight takes no run.
    guard isBenchRun, running, bench != nil, !(paused && benchBusy) else { return }
    if let goal { benchUntil = goal }
    guard paused || goal != nil else { return }
    paused = false
    phase = L.phaseRunning
    benchBusy = true
    awake.hold(true)
    speedMeasure = nil
    send(.pace(benchSpeed))
    send(goal.map { .runUntil($0) } ?? .resume)
    watchBench()
  }

  /// A bench pauses by itself where it was to run until.
  private func watchBench() {
    benchPoll?.cancel()
    let link = link
    benchPoll = Task {
      while !Task.isCancelled && self.link === link && !paused {
        try? await Task.sleep(nanoseconds: 30_000_000)
        guard let reply = await ask(.info), !Task.isCancelled, self.link === link, !paused else { continue }
        if reply.state != "running" {
          paused = true
          phase = L.phasePaused
          benchUntil = nil
          benchBusy = false
          awake.hold(false)
        }
      }
    }
  }

  private func pauseBench() {
    benchPoll?.cancel()
    paused = true
    phase = L.phasePaused
    benchUntil = nil
    let link = link
    send(.pause, reply: { [self] _ in
      guard self.link === link, paused else { return }
      benchBusy = false
      awake.hold(false)
    })
  }

  func stepBench(_ ticks: UInt64) {
    guard isBenchRun, running, paused, !benchBusy, bench != nil else { return }
    benchBusy = true
    send(.step(ns: ticks * 1_000 / 72)) { [self] reply in
      // The state may still be on its way; the step is over when it is here.
      benchStepEnd = (reply.ns * 72 + 999) / 1_000
      finishStep()
    }
  }

  private func finishStep() {
    guard let end = benchStepEnd, let bench, bench.ticks >= end else { return }
    benchStepEnd = nil
    benchBusy = false
  }

  /// The setpoints go to the MCU as the application processor would send
  /// them. A paused bench starts, since nothing moves otherwise.
  func driveBench(_ speed: Double, _ turn: Double, resume: Bool = true) {
    guard isBenchRun, running, bench != nil else { return }
    // Driving ends a wait for a reply or a data byte.
    benchUntil = nil
    send(.drive(speed, turn), reply: { [self] _ in
      if resume && paused && (speed != 0 || turn != 0) { runBench() }
    })
  }

  /// Whether the bench's robot stands in a scene, where it can be placed.
  var benchCanPlace: Bool { running && benchHouse }

  /// Put the robot at `pose` (metres and radians) in the scene, paused.
  func placeBench(at pose: [Double]) {
    guard benchCanPlace, isBenchRun else { return }
    if !paused { pauseBench() }
    send(.place(pose), reply: { [self] _ in poseTrail = [] }, refused: { [self] in failure = $0 })
  }

  private func receiveBench(_ state: Snapshot) {
    if state.motion != nil { physics.drain(physicsReader) }
    recording.append(state.events)
    if let motion = state.motion { recording.appendMotion(motion) }
    if mcuTransfers != recording.total { mcuTransfers = recording.total }
    let lines = recording.consoleLines
    if lines.count > benchLines {
      appendConsole([], mcu: Array(lines.suffix(lines.count - benchLines)))
      benchLines = lines.count
    }
    if let scan = state.lidar {
      recording.scan.append(scan)
      scanBeams = recording.scan.beams
      let next: ScannerState = scan.hz > 0 ? .turning(rpm: Double(scan.hz) * 60) : .stopped
      if scanner != next { scanner = next }
    }
    if liveLedPwmPct != state.ledPwmPct { liveLedPwmPct = state.ledPwmPct }
    // In a scene the pose is the scene's; the odometry frame is another.
    let pose = benchHouse ? state.lidar?.pose : state.motion?.pose
    if let pose, pose.count == 3 {
      livePose = (pose[0], pose[1], pose[2])
      let point = CGPoint(x: pose[0], y: pose[1])
      if poseTrail.last.map({ hypot($0.x - point.x, $0.y - point.y) >= 0.01 }) ?? true {
        poseTrail.append(point)
        if poseTrail.count > LinuxTrail.limit { poseTrail.removeFirst(poseTrail.count - LinuxTrail.limit) }
      }
    }
    counters["virtual"] = String(Double(state.ticks) / 72e6)
    bench = state
    measureSpeed(state.ticks)
    finishStep()
  }

  private func measureSpeed(_ ticks: UInt64) {
    guard !paused else { return speedMeasure = nil }
    let now = ProcessInfo.processInfo.systemUptime
    guard let since = speedMeasure else { return speedMeasure = (now, ticks) }
    if now - since.wall >= 1 {
      effectiveSpeed = Double(ticks - since.ticks) / 72e6 / (now - since.wall)
      speedMeasure = (now, ticks)
    }
  }

  private func failBench(_ message: String) {
    failure = message
    endBench(L.phaseError)
  }

  private func endBench(_ final: String) {
    benchPoll?.cancel()
    send(.stop, refused: { _ in })
    drop(link)
    link = nil
    isBenchRun = false
    benchUntil = nil
    benchBusy = false
    benchStepEnd = nil
    truth = nil
    physicsReader = nil
    awake.hold(false)
    paused = false
    running = false
    effectiveSpeed = nil
    phase = final
  }

  // MARK: Commands to the engine

  /// Whether the run takes commands.
  private var commandable: Bool { link != nil && !stopping && ended == nil }

  /// Tell the engine `command`, after what it was told before. `reply` and
  /// `refused` come back on the main thread while the run is still this one;
  /// without `refused` a refusal is shown.
  private func send(
    _ command: SessionCommand, reply: (@MainActor (SessionReply) -> Void)? = nil,
    refused: (@MainActor (String) -> Void)? = nil
  ) {
    guard let link else { return }
    control.async { [weak self] in
      // A run that did not open has said why.
      guard let session = link.session else { return }
      let result = Result { try session.command(command) }
      DispatchQueue.main.async {
        MainActor.assumeIsolated {
          guard let self, self.link === link else { return }
          switch result {
          case .success(let value): reply?(value)
          case .failure(let error):
            if let refused { refused(error.localizedDescription) } else {
              self.failure = error.localizedDescription
              self.appendConsole([error.localizedDescription], mcu: [])
            }
          }
        }
      }
    }
  }

  private func ask(_ command: SessionCommand) async -> SessionReply? {
    await withCheckedContinuation { continuation in
      guard let link else { return continuation.resume(returning: nil) }
      control.async {
        continuation.resume(returning: try? link.session?.command(command))
      }
    }
  }

  /// Let the session go, where waiting for its end does no harm.
  private func drop(_ link: SessionLink?) {
    guard let link else { return }
    control.async { link.session = nil }
  }

  private struct SetupError: LocalizedError {
    let errorDescription: String?
  }

  /// The selected run: the scene chosen in the app (see `SceneLibrary`), the
  /// robot and its processors.
  private func request() throws -> SessionRequest {
    guard let scene = SceneLibrary.shared.current else {
      throw SetupError(errorDescription: L.errorNoScene)
    }
    return try setup.request(scene: scene, bundled: bundled)
  }

  func start() {
    guard !running else { return }
    guard let frameworks = Bundle.main.privateFrameworksURL else {
      clear()
      phase = L.phaseError
      failure = L.errorIncompleteApp
      return
    }
    do {
      launch(try request(), library: frameworks.appendingPathComponent("libsweepersim_engine.dylib"))
    } catch {
      clear()
      phase = L.phaseError
      failure = error.localizedDescription
      appendConsole([error.localizedDescription], mcu: [])
    }
  }

  /// What the run's thread brings back once its session stands.
  private struct Opened: @unchecked Sendable {
    let session: EngineSession
    let api: TraceLibrary
    /// The bench keeps none: its states have no end.
    let archive: TraceArchive?
    let truth: TruthReader?
    let physics: PhysicsReader?
    let live: RobotLiveReader?
  }

  /// Start one run from explicit locations. `start()` supplies the app
  /// bundle's; checks supply their own. Returns at once: the engine opens and
  /// loads on the control queue.
  func launch(_ request: SessionRequest, library: URL, recordings: URL? = nil) {
    guard !running else { return }
    clear()
    readRobot()
    stopping = false
    ended = nil
    isBenchRun = request.kind == .bench
    boardRun = request.kind == .board
    running = true
    paused = isBenchRun
    phase = isBenchRun ? L.phaseLoading : L.phaseRunning
    if isBenchRun {
      benchRequest = (request, library)
      benchBusy = true
      benchHouse = true
    } else {
      awake.hold(true)
    }
    let link = SessionLink()
    self.link = link
    let pace = isBenchRun ? benchSpeed : 1
    var first = [SessionCommand]()
    if boardRun {
      if traceMCU { first.append(.trace(true)) } else { traceGaps.stop(at: 0) }
      if hasLinux, let robotMapPeriod { first.append(.robotMap(robotMapPeriod)) }
    }
    first.append(.start)
    // The bench waits at reset.
    if !isBenchRun { first.append(.resume) }
    let bench = isBenchRun
    control.async { [weak self, first] in
      var archive: TraceArchive?
      do {
        let runtime = try NativeRuntime.open(library: library)
        guard let trace = TraceLibrary.load(library) else { throw CocoaError(.executableLink) }
        if !bench {
          archive = try TraceArchive(
            api: trace, recordings: try recordings ?? Recordings.directory(), telemetry: true)
        }
        // The readers are made before the run: what is published by then
        // belongs to the run before it.
        let (truth, physics, live) = (
          runtime.truthReader(), runtime.physicsReader(bench: bench), bench ? nil : runtime.robotLiveReader())
        let session = try EngineSession(
          runtime, configuration: request.configuration(pace: pace, recordDescriptor: archive?.descriptor))
        link.session = session
        let opened = Opened(
          session: session, api: trace, archive: archive, truth: truth, physics: physics, live: live)
        DispatchQueue.main.async {
          MainActor.assumeIsolated { self?.opened(opened, link: link, library: library) }
        }
        for command in first { try session.command(command) }
      } catch {
        let message = error.localizedDescription
        if let session = link.session {
          // The reader of the text records why, after what the run said.
          link.failure = message
          // End that text, then let the session go.
          _ = try? session.command(.stop)
          link.session = nil
        } else {
          try? archive?.write(contentsOf: Data((message + "\n").utf8))
        }
        DispatchQueue.main.async {
          MainActor.assumeIsolated { self?.fail(link, message) }
        }
      }
    }
  }

  /// A run that could not be started.
  private func fail(_ link: SessionLink, _ message: String) {
    guard self.link === link else { return }
    if isBenchRun { return failBench(message) }
    self.link = nil
    awake.hold(false)
    running = false
    paused = false
    truth = nil
    physicsReader = nil
    robotLive.attach(nil)
    phase = L.phaseError
    failure = message
    appendConsole([message], mcu: [])
  }

  private func opened(_ opened: Opened, link: SessionLink, library: URL) {
    guard self.link === link else { return }
    physics.attach(library: library)
    truth = opened.truth
    physicsReader = opened.physics
    rawOutputURL = opened.archive?.url
    recording = LinuxRun.emptyRecording(opened.api)
    if let archive = opened.archive {
      robotLive.attach(opened.live)
      brushes.attach(physics.shared)
      readText(opened.session, archive: archive, link: link)
    } else {
      readBench(opened.session, link: link)
    }
  }

  /// The robot's text, read on a thread of its own and collected from here.
  private func readText(_ session: EngineSession, archive: TraceArchive, link: SessionLink) {
    let output = LinuxOutput(trace: archive.api)
    let control = control
    // The reader only writes into the collector. Archiving and parsing
    // happen on its thread, so a slow disk or layout never holds the lock
    // the simulation needs.
    let reader = Thread { [weak self] in
      var result: Result<SessionReply, Error>?
      // Once the text has ended, ask how the run did and record a failure.
      let readRows = { output.receive(pose: try session.newestPose(), trail: try session.changedTrail()) }
      output.read(archive: archive) {
        let data = try session.read()
        try readRows()
        return data
      } last: {
        let (reply, refused) = control.sync { (Result { try session.command(.stop) }, link.failure) }
        result = reply
        // What the run told last, kept by the engine when it stopped.
        try? readRows()
        return refused ?? Self.problem(reply)
      }
      DispatchQueue.main.async {
        MainActor.assumeIsolated {
          guard let self, self.link === link else { return }
          self.ended = result
        }
      }
    }
    reader.name = "sweepersim-text"
    reader.qualityOfService = .userInitiated
    reader.start()

    Task {
      var outputFinished = false
      var outputFailed = false
      var quitSent = false
      while self.link === link {
        // Include the last steps before detaching, even after the text ends.
        if let sample = truth?.read() { brushes.samples.record(sample) }
        physics.drain(physicsReader)
        // An emulated board's own text says what it reaches.
        if !boardRun, !stopping, let ticks = physics.latest?.ticks { measureSpeed(ticks) }
        if !outputFinished {
          let batch = output.take()
          apply(batch)
          if let failure = batch.failure {
            outputFailed = true
            appendConsole([L.errorOutput(detail: failure)], mcu: [])
          }
          outputFinished = batch.finished
        }
        brushes.collect(physics)
        if outputFinished, let ended {
          finish(ended, outputFailed: outputFailed)
          break
        }
        if outputFailed && !quitSent && !stopping {
          quitSent = true
          send(.stop, refused: { _ in })
        }
        try? await Task.sleep(nanoseconds: 50_000_000)
      }
    }
  }

  /// Why the run did not end well, nil when it did.
  nonisolated private static func problem(_ result: Result<SessionReply, Error>) -> String? {
    switch result {
    case .success(let reply): reply.error
    case .failure(let error): error.localizedDescription
    }
  }

  private func finish(_ result: Result<SessionReply, Error>, outputFailed: Bool) {
    let problem = Self.problem(result)
    if let problem {
      if failure == nil { failure = problem }
      appendConsole([problem], mcu: [])
    }
    drop(link)
    link = nil
    truth = nil
    physicsReader = nil
    robotLive.attach(nil)
    ended = nil
    awake.hold(false)
    paused = false
    running = false
    phase = outputFailed ? L.phaseOutputError
      : (problem != nil ? L.phaseError : (stopping ? L.phaseStopped : L.phaseFinished))
  }

  /// The bench's states, one line each, read on a thread of its own. It hands
  /// over the next only when the last is shown, so a fast run waits for the
  /// window and not the other way round.
  private func readBench(_ session: EngineSession, link: SessionLink) {
    let control = control
    let reader = Thread { [weak self] in
      let shown = DispatchSemaphore(value: 0)
      let decoder = JSONDecoder()
      var framer = LinuxLineFramer()
      var first = true
      do {
        while let data = try session.read() {
          var states = [Result<Snapshot, Error>]()
          framer.push(data) { line in states.append(Result { try decoder.decode(Snapshot.self, from: Data(line.utf8)) }) }
          guard !states.isEmpty else { continue }
          let starts = first
          first = false
          DispatchQueue.main.async {
            MainActor.assumeIsolated {
              for (i, state) in states.enumerated() {
                guard let self, self.link === link else { break }
                self.takeBench(state, first: starts && i == 0)
              }
            }
            shown.signal()
          }
          shown.wait()
        }
      } catch {
        let message = error.localizedDescription
        DispatchQueue.main.async {
          MainActor.assumeIsolated {
            guard let self, self.link === link else { return }
            self.failBench(message)
          }
        }
        return
      }
      control.async {
        let result = Result { try session.command(.stop) }
        DispatchQueue.main.async {
          MainActor.assumeIsolated {
            guard let self, self.link === link else { return }
            if case .success(let reply) = result, let error = reply.error { self.failBench(error) }
          }
        }
      }
    }
    reader.name = "sweepersim-text"
    reader.qualityOfService = .userInitiated
    reader.start()
  }

  private func takeBench(_ line: Result<Snapshot, Error>, first: Bool) {
    var state: Snapshot
    switch line {
    case .success(let decoded): state = decoded
    case .failure(let error): return failBench(error.localizedDescription)
    }
    guard state.regs.count == 23, state.peripherals.count == 13 else {
      return failBench(L.errorRegistersIncomplete)
    }
    if first {
      // A refused start leaves the bench without a scene, and says why.
      if let refusal = state.error {
        failure = refusal
        benchHouse = false
      }
      phase = L.phasePaused
      benchBusy = false
    }
    receiveBench(state)
    if !first, let error = state.error { failBench(error) }
  }

  private func appendConsole(_ linux: [String], mcu: [String],
    linuxTotal: Int? = nil, mcuTotal: Int? = nil
  ) {
    let limit = LinuxOutput.consoleLimit
    if !linux.isEmpty {
      logRevision += linuxTotal ?? linux.count
      log = Array(log.suffix(max(0, limit - linux.count))) + Array(linux.suffix(limit))
    }
    if !mcu.isEmpty {
      mcuLogRevision += mcuTotal ?? mcu.count
      mcuLog = Array(mcuLog.suffix(max(0, limit - mcu.count))) + Array(mcu.suffix(limit))
    }
  }

  func apply(_ batch: LinuxOutput.Batch) {
    appendConsole(batch.linux.lines, mcu: batch.mcu.lines,
      linuxTotal: batch.linux.total, mcuTotal: batch.mcu.total)
    // A write, even of the same value, has its readers built again.
    if failure == nil, let error = batch.engineError { failure = error }
    for request in batch.brushRequests { brushes.request(request) }
    if let values = batch.core {
      counters = values
      syncGapMs = batch.gap
      syncLagging = batch.lagging
      effectiveSpeed = paused ? nil : batch.speed
    }
    if let led = batch.led, liveLedPwmPct != led { liveLedPwmPct = led }
    if batch.beamsChanged { scanBeams = batch.beams }
    if let scanner = batch.scanner, scanner != self.scanner { self.scanner = scanner }
    if let shared = physics.shared, !batch.sharedMap.isEmpty {
      var map = robotMap
      if map.receive(batch.sharedMap, from: shared) { robotMap = map }
    }
    if !batch.events.isEmpty {
      recording.append(rows: batch.events)
      mcuTransfers = recording.total
    }
    if let trail = batch.trail { poseTrail = trail }
    if let row = batch.pose {
      let pose = (x: row.x, y: row.y, yaw: row.yaw)
      if livePose.map({ $0 != pose }) ?? true { livePose = pose }
      if phase == L.phaseWaitingForStart { phase = L.phaseExploring }
    }
  }

  func togglePause() {
    if isBenchRun {
      if paused { runBench() } else { pauseBench() }
      return
    }
    guard commandable else { return }
    send(paused ? .resume : .pause)
    paused.toggle()
    phase = paused ? L.phasePaused : L.phaseRunning
  }

  func stop() {
    if isBenchRun {
      endBench(L.phaseStopped)
      return
    }
    guard commandable else { return }
    send(.stop, refused: { [self] in failure = $0 })
    stopping = true
    phase = L.phaseStopping
  }

  func sendRobotKey(_ key: String) {
    let buttons = ["A": "start", "B": "dock", "C": "spot"]
    guard commandable, !isBenchRun, let button = buttons[key] else { return }
    // A firmware session acknowledges a duration only. Keep the key of one
    // that was taken. The board reports its own key and acknowledgement.
    send(.button(button), reply: { [self] _ in
      if !boardRun, let request = BrushRequest(key: key) { brushes.request(request) }
    })
  }

  func sendUART0(_ text: String) {
    guard commandable, boardRun else { return }
    send(.console(Data((text + "\n").utf8)))
  }
}

/// The native clock reconstructs AP time from POSE and its surrounding events.
/// The fitter owns the lag correction. MCU ticks are only used by coverage.
enum ViewMapInput: Sendable {
  case clock(String)
  case map(String, Double, grid: Bool, pose: Bool, status: Bool, pathCount: Int?, reason: String?)
}

/// Presentation metadata that does not change the native fit or route.
extension RobotMapModel {
  @MainActor mutating func receive(_ lines: [ViewMapInput], from view: NativeView) -> Bool {
    var reason: String?
    var poseTime: Double?
    var gridTime: Double?
    var pathCount: Int?
    var accepted = false
    for line in lines {
      guard case .map(let text, let t, let grid, let pose, let status, let count, let detail) = line else {
        if case .clock(let text) = line { view.line(text, clock: true) }
        continue
      }
      guard view.line(text) else { continue }
      accepted = true
      time = t
      if status { reason = detail }
      if grid { gridTime = t }
      if pose { poseTime = t; pathCount = count }
    }
    guard accepted, let state = view.mapState(), let time else { return false }
    switch state.state {
    case 1: status = RobotMapStatus.none
    case 2: status = .empty
    case 3:
      if let reason { status = .unreadable(reason: reason) }
      else if case .unreadable = status {} else { status = .unreadable(reason: "unknown") }
    case 4: status = .ok
    default: status = nil
    }
    if state.width == 0 || state.height == 0 {
      grid = nil
    } else if grid == nil || gridRevision != Int(state.gridRevision) {
      let w = Int(state.width), h = Int(state.height)
      guard w <= RobotMapGrid.size, h <= RobotMapGrid.size, let cells = view.grid(count: w*h) else { return false }
      grid = RobotMapGrid(t: gridTime ?? time, x: Int(state.x), y: Int(state.y), width: w, height: h,
        cells: cells, walls: cells.count(where: { $0 == RobotMapGrid.wall }),
        free: cells.count(where: { $0 == RobotMapGrid.free }))
    }
    gridRevision = Int(state.gridRevision)
    if let found = view.rooms(after: UInt64(roomsRevision)) {
      if Int(found.info.revision) != roomsRevision {
        rooms = found.cells.isEmpty
          ? nil
          : RobotMapRooms(
            x: Int(found.info.x), y: Int(found.info.y), width: Int(found.info.width),
            height: Int(found.info.height), cells: found.cells,
            labels: found.labels.map {
              .init(id: Int($0.id), column: Int($0.column), row: Int($0.row), cells: Int($0.cells))
            })
        roomsRevision = Int(found.info.revision)
      }
    }
    pathGap = state.flags & 2 != 0
    if let points = view.path(count: Int(state.routeCount)) { path = points }
    if state.state == 1 { pose = nil }
    else if let t = poseTime {
      pose = RobotMapPose(t: t, valid: state.flags & 1 != 0, x: state.xMM, y: state.yMM,
                          yaw: state.yaw, pathCount: pathCount ?? path.count)
    }
    pairCount = Int(state.pairCount)
    fit = state.flags & 4 == 0 ? nil : RobotMapFit(rotation: state.angle,
        translation: SIMD2(state.tx, state.ty), rms: state.rms, peak: state.peak, pairs: pairCount)
    return true
  }
}
