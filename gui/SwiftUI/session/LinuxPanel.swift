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
    var pose: (x: Double, y: Double, yaw: Double, rays: Int)?
    var trailChanged = false, beamsChanged = false
    var trail = [CGPoint]()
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
    if result.trailChanged {
      result.trail = Array(UnsafeBufferPointer(start: latest.points, count: Int(latest.pointCount)))
    }
    if result.beamsChanged {
      result.beams = UnsafeBufferPointer(start: latest.beams, count: Int(latest.beamCount)).map(Beam.init)
    }
    pending = Batch()
    return result
  }

  private func update(_ body: (inout Batch) -> Void) {
    lock.lock()
    defer { lock.unlock() }
    body(&pending)
  }

  func read(_ input: FileHandle, archive: TraceArchive) {
    var framer = LinuxLineFramer()
    var failure: String?
    // Take whatever has arrived. FileHandle.read(upToCount:) waits on a pipe
    // until the whole buffer has filled, which holds the display back by
    // seconds when the run produces little output.
    var buffer = [UInt8](repeating: 0, count: 64 * 1024)
    do {
      while true {
        let count = buffer.withUnsafeMutableBytes {
          Darwin.read(input.fileDescriptor, $0.baseAddress, $0.count)
        }
        if count < 0 {
          if errno == EINTR { continue }
          throw POSIXError(POSIXErrorCode(rawValue: errno) ?? .EIO)
        }
        if count == 0 { break }
        let data = Data(buffer[..<count])
        // Archive the exact output bytes before any UI filtering.
        try archive.write(contentsOf: data)
        framer.push(data, emit: consume)
      }
      framer.finish(emit: consume)
    } catch {
      failure = error.localizedDescription
    }
    do { try archive.close() } catch {
      failure = [failure, error.localizedDescription].compactMap { $0 }.joined(separator: "; ")
    }
    do { try input.close() } catch {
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
      if v.has(16) { batch.trailChanged = true }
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
      case 4:
        if let n = Int(exactly: v.rays) { batch.pose = (v.x,v.y,v.yaw,n) }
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
  var modelURL: URL? {
    Bundle.main.resourceURL.flatMap {
      RobotCatalog.modelURL(arguments: ["--robot", modelName], environment: nil,
        robots: $0.appendingPathComponent("robots"))
    }
  }
  /// The drawn figures of the chosen robot, taken when it is chosen and again
  /// for every session.
  private(set) var geometry: Result<RobotGeometry, Error>
  /// Counts those readings, so that what was built from one is built again.
  private(set) var robotReadings = 0
  private func readRobot() {
    geometry = RobotCatalog.geometry(of: modelName)
    robotReadings += 1
    if let url = modelURL { brushes.controls = try? BrushControls(url: url) }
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
  private(set) var syncLagging: Bool?
  private(set) var syncGapMs: Double?

  /// Why the engine refused or ended the run, from its error line (for
  /// instance a start pose inside an obstacle of the scene's mesh), or why
  /// the app could not start it; nil otherwise. The window shows it.
  var failure: String?

  /// Current robot world pose from POSE lines. nil when no run has reported one.
  private(set) var livePose: (x: Double, y: Double, yaw: Double, rays: Int)? {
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
      guard traceMCU != oldValue, boardRun, let native, !stopping, nativeStatus == nil else { return }
      if running {
        if traceMCU { traceGaps.start(at: mcuNow) } else { traceGaps.stop(at: mcuNow) }
      }
      native.send(traceMCU ? "trace on" : "trace off")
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
  /// turns it off. Sent with the `robot-map` command before the first tick.
  var robotMapPeriod: Double? = 2 {
    didSet {
      guard robotMapPeriod != oldValue, boardRun, hasLinux, let native, !stopping, nativeStatus == nil else { return }
      native.send(Self.robotMapCommand(robotMapPeriod))
    }
  }

  static func robotMapCommand(_ period: Double?) -> String {
    period.map { "robot-map \($0)" } ?? "robot-map off"
  }

  /// Most-recent TIM2 CH3 LED PWM percentage reported by this run's MCU.
  /// Nil until the first LED_PWM line is received. On the bench it is the MCU's own register.
  private(set) var liveLedPwmPct: Double?

  private var stopping = false
  /// The simulation runs on its own threads inside this process.
  private var native: NativeRuntime?
  /// The engine's own true state for the run in progress; nil without one.
  /// Not published: the scene view reads it by itself, at its own rate.
  private(set) var truth: TruthReader?
  private(set) var physicsReader: PhysicsReader?
  let physics = PhysicsHistory()
  let robotLive = RobotLive()
  let brushes = BrushLayer()
  private var nativeStatus: Int32?
  /// Only the Linux board has a serial console to type into.
  private var boardRun = false

  func clear() {
    log = []
    mcuLog = []
    logRevision = 0
    mcuLogRevision = 0
    if !running {
      rawOutputURL = nil
      nativeStatus = nil
    }
    counters = [:]
    syncLagging = nil
    syncGapMs = nil
    effectiveSpeed = nil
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
    benchInputs = nil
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
  var benchSpeed = 1.0
  private struct BenchInputs {
    let image: Data
    let ramKiB: Int
    let robot: String?
    let library: URL
    let scene: String?
  }
  private var benchInputs: BenchInputs?
  private var benchEngine: Engine?
  private var benchLoop: Task<Void, Never>?
  private var benchClosing: Task<Void, Never>?
  private var benchEpoch = 0
  private var benchMark: UInt64 = 0
  private var benchLines = 0
  private var benchHouse = false
  private let awake = Awake()

  /// Start the bench on one flash image, paused at reset. `scene` is the
  /// engine's command for the scene the robot stands in.
  func launchBench(
    image: Data, ramKiB: Int = 64, robot: String?, library: URL, scene: String?
  ) {
    guard !running else { return }
    clear()
    readRobot()
    guard let trace = TraceLibrary.load(library) else {
      phase = L.phaseError
      failure = CocoaError(.executableLink).localizedDescription
      return
    }
    recording = LinuxRun.emptyRecording(trace)
    benchInputs = BenchInputs(
      image: image, ramKiB: ramKiB, robot: robot, library: library, scene: scene)
    benchEpoch += 1
    let epoch = benchEpoch
    let engine = Engine(library)
    benchEngine = engine
    physics.attach(library: library)
    boardRun = false
    benchHouse = false
    running = true
    paused = true
    phase = L.phaseLoading
    benchBusy = true
    let closing = benchClosing
    benchLoop = Task {
      await closing?.value
      do {
        guard epoch == benchEpoch else { return }
        var state = try await engine.start(image: image, ram: ramKiB, robot: robot)
        let readers = await engine.readers
        guard epoch == benchEpoch else { return }
        truth = readers?.truth
        physicsReader = readers?.physics
        if state.error == nil, let scene {
          let placed = try await engine.request(scene)
          guard epoch == benchEpoch else { return }
          // A refused start leaves the bench without a scene, and says why.
          if let refusal = placed.error { failure = refusal } else {
            state = placed
            benchHouse = true
          }
        }
        phase = L.phasePaused
        benchBusy = false
        receiveBench(state)
      } catch { if epoch == benchEpoch { failBench(error.localizedDescription) } }
    }
  }

  /// Cold start: the same image, from reset.
  func resetBench() {
    guard isBench, let inputs = benchInputs else { return }
    if benchEngine != nil { endBench(L.phaseStopped) }
    launchBench(
      image: inputs.image, ramKiB: inputs.ramKiB, robot: inputs.robot, library: inputs.library,
      scene: inputs.scene)
  }

  /// Run, or run until the next reply or IMU read. The bench pauses there.
  func runBench(until goal: BenchGoal? = nil) {
    // A paused bench with a step or its last run still in flight takes no run.
    guard let engine = benchEngine, let state = bench, running, !(paused && benchBusy) else { return }
    var askVersion = false
    if let goal {
      benchUntil = goal
      benchMark = goal == .reply ? state.replies : state.dataBytes
      // Once the version has arrived, only a new request brings a reply.
      askVersion = goal == .reply && state.version
    }
    guard paused else {
      if askVersion { commandBench("version") }
      return
    }
    paused = false
    phase = L.phaseRunning
    benchBusy = true
    awake.hold(true)
    let epoch = benchEpoch
    let rate = benchSpeed
    benchLoop = Task {
      var start = ProcessInfo.processInfo.systemUptime
      var startTick = state.ticks
      do {
        try await engine.play(rate: rate, requestVersion: askVersion) { [self] state in
          guard epoch == benchEpoch else { return nil }
          receiveBench(state)
          guard running, !paused else { return nil }
          if benchUntil == .imu && state.dataBytes > benchMark { return nil }
          if benchUntil == .reply && state.version && state.replies > benchMark { return nil }
          let now = ProcessInfo.processInfo.systemUptime
          if now - start >= 0.35 {
            effectiveSpeed = Double(state.ticks - startTick) / 72e6 / (now - start)
            start = now
            startTick = state.ticks
          }
          return benchSpeed
        }
      } catch { if epoch == benchEpoch { failBench(error.localizedDescription) } }
      guard epoch == benchEpoch, running else { return }
      paused = true
      phase = L.phasePaused
      benchUntil = nil
      benchBusy = false
      awake.hold(false)
    }
  }

  private func pauseBench() {
    paused = true
    phase = L.phasePaused
    benchUntil = nil
    // The quantum in flight is still delivered before the loop ends.
    benchLoop?.cancel()
  }

  func stepBench(_ ticks: UInt64) {
    guard running, paused, !benchBusy, bench != nil else { return }
    benchBusy = true
    commandBench("step \(ticks)") { [self] in benchBusy = false }
  }

  /// The setpoints go to the MCU as the application processor would send
  /// them. A paused bench starts, since nothing moves otherwise.
  func driveBench(_ speed: Double, _ turn: Double, resume: Bool = true) {
    commandBench("drive \(speed) \(turn)") { [self] in
      if resume && paused && (speed != 0 || turn != 0) { runBench() }
    }
  }

  /// Whether the bench's robot stands in a scene, where it can be placed.
  var benchCanPlace: Bool { running && benchHouse }

  /// Put the robot at `pose` (metres and radians) in the scene, paused.
  func placeBench(at pose: [Double]) {
    guard benchCanPlace, let engine = benchEngine, let scene = benchInputs?.scene else { return }
    if !paused { pauseBench() }
    let epoch = benchEpoch
    Task {
      do {
        let reply = try await engine.request(NativeRuntime.placing(scene, at: pose))
        guard epoch == benchEpoch else { return }
        if let refusal = reply.error {
          failure = refusal
          return
        }
        poseTrail = []
        receiveBench(reply)
      } catch { if epoch == benchEpoch { failBench(error.localizedDescription) } }
    }
  }

  private func commandBench(_ command: String, then: (() -> Void)? = nil) {
    guard let engine = benchEngine, running, bench != nil else { return }
    let epoch = benchEpoch
    Task {
      do {
        let reply = try await engine.request(command)
        guard epoch == benchEpoch else { return }
        // A command receipt never replaces a newer state of a running bench.
        if reply.ticks >= (bench?.ticks ?? 0) { receiveBench(reply) }
        then?()
      } catch { if epoch == benchEpoch { failBench(error.localizedDescription) } }
    }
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
      livePose = (pose[0], pose[1], pose[2], scanBeams.count)
      let point = CGPoint(x: pose[0], y: pose[1])
      if poseTrail.last.map({ hypot($0.x - point.x, $0.y - point.y) >= 0.01 }) ?? true {
        poseTrail.append(point)
        if poseTrail.count > LinuxTrail.limit { poseTrail.removeFirst(poseTrail.count - LinuxTrail.limit) }
      }
    }
    counters["virtual"] = String(Double(state.ticks) / 72e6)
    bench = state
    if let error = state.error { failBench(error) }
  }

  private func failBench(_ message: String) {
    failure = message
    endBench(L.phaseError)
  }

  private func endBench(_ final: String) {
    benchEpoch += 1
    benchLoop?.cancel()
    if let engine = benchEngine { benchClosing = Task { await engine.close() } }
    benchEngine = nil
    benchUntil = nil
    benchBusy = false
    truth = nil
    physicsReader = nil
    awake.hold(false)
    paused = false
    running = false
    effectiveSpeed = nil
    phase = final
  }

  private struct SetupError: LocalizedError {
    let errorDescription: String?
  }

  /// Describe the selected run: the scene chosen in the app (see
  /// `SceneLibrary`), as the engine reads it, and the chosen processors.
  private func job(frameworks: URL) throws -> (job: NativeRuntime.Job, scene: String) {
    guard let sceneFile = SceneLibrary.shared.current else {
      throw SetupError(errorDescription: L.errorNoScene)
    }
    let scene = try NativeRuntime.sceneCommand(
      library: frameworks.appendingPathComponent("libsweepersim_engine.dylib"), scene: sceneFile)
    return (try setup.job(scene: scene, bundled: bundled), scene)
  }

  func start() {
    guard !running else { return }
    let meta = Bundle.main
    guard let frameworks = meta.privateFrameworksURL else {
      clear()
      phase = L.phaseError
      failure = L.errorIncompleteApp
      return
    }
    let library = frameworks.appendingPathComponent("libsweepersim_engine.dylib")
    do {
      let (job, scene) = try job(frameworks: frameworks)
      if case .bench(let image, let ramKiB, let robot) = job {
        launchBench(image: image, ramKiB: ramKiB, robot: robot, library: library, scene: scene)
      } else {
        launch(job, library: library, recordings: try Recordings.directory())
      }
    } catch {
      clear()
      phase = L.phaseError
      failure = error.localizedDescription
      appendConsole([error.localizedDescription], mcu: [])
    }
  }

  /// Start one run from explicit locations. `start()` supplies the app
  /// bundle's; checks supply their own.
  func launch(_ job: NativeRuntime.Job, library: URL, recordings: URL) {
    guard !running else { return }
    clear()
    readRobot()
    stopping = false
    paused = false
    let pipe = Pipe()
    let writer = pipe.fileHandleForWriting
    let runtime: NativeRuntime
    let archive: TraceArchive
    do {
      guard fcntl(writer.fileDescriptor, F_SETNOSIGPIPE, 1) != -1 else {
        throw POSIXError(POSIXErrorCode(rawValue: errno) ?? .EIO)
      }
      runtime = try NativeRuntime.open(library: library)
      guard let trace = TraceLibrary.load(library) else { throw CocoaError(.executableLink) }
      recording = LinuxRun.emptyRecording(trace)
      switch job {
      case .board, .firmware: archive = try TraceArchive(api: trace, recordings: recordings, recording: runtime)
      case .bench: archive = try TraceArchive(api: trace, recordings: recordings)
      }
      rawOutputURL = archive.url
    } catch {
      phase = L.phaseError
      failure = error.localizedDescription
      appendConsole([error.localizedDescription], mcu: [])
      return
    }
    // The simulation thread only writes into the pipe. Archiving and parsing
    // happen on their own queue, so a slow disk or layout never holds the
    // lock the simulation needs.
    physics.attach(library: library)
    brushes.attach(physics.shared)
    let output = LinuxOutput(trace: archive.api)
    let reader = pipe.fileHandleForReading
    DispatchQueue(label: "LinuxRun.stdout", qos: .userInitiated).async {
      output.read(reader, archive: archive)
    }
    if case .board = job { boardRun = true } else { boardRun = false }
    native = runtime
    truth = runtime.truthReader()
    physicsReader = runtime.physicsReader()
    robotLive.attach(runtime.robotLiveReader())
    nativeStatus = nil
    running = true
    phase = L.phaseRunning

    var commands = [String]()
    if boardRun {
      if traceMCU { commands.append("trace on") } else { traceGaps.stop(at: 0) }
      if hasLinux, robotMapPeriod != nil { commands.append(Self.robotMapCommand(robotMapPeriod)) }
    }
    let started = runtime.start(job, initialCommands: commands, onData: { data in
      do {
        try writer.write(contentsOf: data)
      } catch {
        runtime.requestStop()
      }
    }, onExit: { [weak self] status in
      try? writer.close()
      Task { @MainActor in
        guard let self, self.native === runtime else { return }
        self.nativeStatus = status
      }
    })
    if !started {
      try? writer.close()
      nativeStatus = -1
      appendConsole([L.errorCannotStart], mcu: [])
    }

    Task {
      var outputFinished = false
      var outputFailed = false
      var quitAccepted = false
      while native === runtime {
        // Include the last steps before detaching, even after stdout ends.
        if let sample = truth?.read() { brushes.samples.record(sample) }
        physics.drain(physicsReader)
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
        if outputFinished, let status = nativeStatus {
          native = nil
          truth = nil
          physicsReader = nil
          robotLive.attach(nil)
          nativeStatus = nil
          paused = false
          running = false
          phase = outputFailed ? L.phaseOutputError : (status != 0 ? L.phaseError : (stopping ? L.phaseStopped : L.phaseFinished))
          break
        }
        // A full control queue can reject quit. Retry at the same bounded
        // cadence as output collection, never on the simulation thread.
        if (stopping || outputFailed) && !quitAccepted && nativeStatus == nil {
          quitAccepted = runtime.requestStop()
        }
        try? await Task.sleep(nanoseconds: 50_000_000)
      }
    }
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
    if let pose = batch.pose {
      if livePose.map({ $0 != pose }) ?? true { livePose = pose }
      if batch.trailChanged { poseTrail = batch.trail }
      if phase == L.phaseWaitingForStart { phase = L.phaseExploring }
    }
  }

  func togglePause() {
    if benchEngine != nil {
      if paused { runBench() } else { pauseBench() }
      return
    }
    guard let native, !stopping, nativeStatus == nil,
      native.send(paused ? "resume" : "pause")
    else { return }
    paused.toggle()
    phase = paused ? L.phasePaused : L.phaseRunning
  }

  func stop() {
    if benchEngine != nil {
      endBench(L.phaseStopped)
      return
    }
    guard native != nil, !stopping, nativeStatus == nil else { return }
    stopping = true
    phase = L.phaseStopping
    // The output collector sends quit and retries it if the queue is full.
  }

  func sendRobotKey(_ key: String) {
    guard let native, !stopping, nativeStatus == nil, !key.isEmpty,
      !key.utf8.contains(where: { $0 == 0 || $0 == 10 || $0 == 13 })
    else { return }
    // A firmware session acknowledges a duration only. Keep the key of a successful
    // enqueue. The board reports its own key and acknowledgement instead.
    if native.send("key \(key)"), !boardRun, let request = BrushRequest(key: key) {
      brushes.request(request)
    }
  }

  func sendUART0(_ text: String) {
    guard let native, boardRun, !stopping, nativeStatus == nil else { return }
    // Two hexadecimal digits per byte have to fit one runtime command.
    let bytes = Array((text + "\n").utf8)
    let chunk = (NativeRuntime.commandLimit - "uart0 ".count) / 2
    for start in stride(from: 0, to: bytes.count, by: chunk) {
      let hex = bytes[start..<min(start + chunk, bytes.count)]
        .map { String(format: "%02X", $0) }.joined()
      guard native.send("uart0 \(hex)") else { return }
    }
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
