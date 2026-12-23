// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI
import UniformTypeIdentifiers

enum RobotExecutionMode: String, CaseIterable, Identifiable {
  case oem, custom, sil
  var id: String { rawValue }
  var title: String {
    switch self {
    case .oem: "Built-in OEM"
    case .custom: "Custom"
    case .sil: "SIL"
    }
  }
}

/// Simulation profiles. The mechanical preview has its own wider catalog.
/// These are SDF identifiers, never CPU role or processor ABI numbers.
enum RobotProfile: String, CaseIterable {
  case s50 = "roborock_s50"
  var title: String { Strings.robotName }
  var model: MechanicsModel { .s50 }
  var library: String { "libsweepersim_fw_s50.dylib" }
}

struct RobotImageFields: View {
  @ObservedObject var run: LinuxRun
  private func choose(_ title: String, library: Bool, use: (URL) -> Void) {
    let panel = NSOpenPanel()
    panel.title = title
    panel.allowsMultipleSelection = false
    panel.canChooseFiles = true
    panel.canChooseDirectories = false
    if library, let type = UTType(filenameExtension: "dylib") { panel.allowedContentTypes = [type] }
    if panel.runModal() == .OK, let url = panel.url, !run.running {
      use(url)
    }
  }

  /// The menu makes the ABI explicit. A file may export more than one.
  private func processor(_ ap: Bool, slot: Binding<NativeRuntime.Processor?>) -> some View {
    let processor = ap ? "R16" : "STM32F103"
    let image = ap ? "Linux kernel" : "MCU firmware"
    let demo = ap ? "libsweepersim_node_s50_ap.dylib" : RobotProfile.s50.library
    return Group {
      Menu("Choose \(processor)…") {
        Button("Built-in OEM") { slot.wrappedValue = nil }
        Button("Choose \(image)…") {
          choose(image, library: false) { slot.wrappedValue = .image($0) }
        }
        Button("Choose processor library…") {
          choose("Choose \(processor) library", library: true) { slot.wrappedValue = .library($0) }
        }
        if let file = run.example(demo) {
          Button("Rust demo · MMIO") { slot.wrappedValue = .library(file) }
        }
      }.fixedSize()
      if let selected = slot.wrappedValue {
        Text("\(selected.local ? "MMIO" : image) · \(selected.file.path)").lineLimit(1).truncationMode(.middle)
      } else {
        Text("Built-in OEM · \(image)")
      }
    }
  }

  private func sil(_ navigation: Bool) -> some View {
    let name = navigation ? "Navigation" : "MCU"
    let selection = navigation ? run.navigationLibrary : run.mcuLibrary
    return Group {
      HStack {
        Button("Choose \(name) Library…") {
          choose("Choose \(name) Library", library: true) { url in
            if navigation { run.navigationLibrary = url } else { run.mcuLibrary = url }
          }
        }
        if selection != nil {
          Button("Clear") {
            if navigation { run.navigationLibrary = nil } else { run.mcuLibrary = nil }
          }
        }
      }
      Text(selection?.path ?? (run.example(run.robot.library) == nil ? "No library selected" : "Rust demo · \(run.robot.library)"))
        .lineLimit(1).truncationMode(.middle)
    }
  }

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      switch run.executionMode {
      case .oem:
        Text("The OEM images from the app bundle are used.")
      case .custom:
        processor(true, slot: $run.apChoice)
        processor(false, slot: $run.mcuChoice)
      case .sil:
        sil(true)
        if run.robot == .s50 { sil(false) }
      }
    }
  }
}

enum LinuxProfile: String, CaseIterable {
  case services, boot, isolated, explore

  var title: String {
    switch self {
    case .services: "OEM services"
    case .boot: "Boot and UART"
    case .isolated: "Isolated Linux"
    case .explore: "Exploration, 15 min"
    }
  }

  var detail: String {
    switch self {
    case .services:
      "RoboController and a separate STM32 instance on UART2. The V6 map is not installed in Linux."
    case .boot:
      "BusyBox, two synthetic V6 scans on UART1 and version requests to the STM32 on UART2."
    case .isolated: "Kernel, BusyBox and init. The UART1 and UART2 inputs stay disconnected."
    case .explore:
      "Simulated autonomous exploration, 900 s. Starts automatically after 120 s. POSE positions come from stdout."
    }
  }
}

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
// exact format is documented at `RobotMap` in crates/sim-core/src/allwinner_r16/map_publish.rs.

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
        batch.failure = "Cannot read the live stream."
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

@MainActor
final class LinuxRun: ObservableObject {
  @Published private(set) var robot: RobotProfile = .s50
  @Published private var s50Mode: RobotExecutionMode = Bundle.main.object(forInfoDictionaryKey: "FirmwareReference") == nil || Bundle.main.object(forInfoDictionaryKey: "AllwinnerR16LinuxRoot") == nil ? .sil : .oem
  @Published var apChoice: NativeRuntime.Processor?
  @Published var mcuChoice: NativeRuntime.Processor?
  @Published private var navigation = [RobotProfile: URL]()
  @Published var mcuLibrary: URL?
  private var startupChoice: String?
  var executionMode: RobotExecutionMode {
    get { robot == .s50 ? s50Mode : .sil }
    set { if robot == .s50 && !running { s50Mode = newValue } }
  }
  var navigationLibrary: URL? {
    get { navigation[robot] }
    set { navigation[robot] = newValue }
  }
  var hasBoard: Bool { robot == .s50 && executionMode != .sil }
  var hasLinux: Bool { hasBoard && !(executionMode == .custom && apChoice?.local == true) }
  var localMCU: Bool { executionMode == .custom && mcuChoice?.local == true }
  var mcuFile: String? {
    if executionMode == .custom, let mcuChoice { return mcuChoice.file.lastPathComponent }
    guard hasBoard else { return nil }
    return (Bundle.main.object(forInfoDictionaryKey: "FirmwareReference") as? String).map { URL(fileURLWithPath: $0).lastPathComponent }
  }
  var modelName: String {
    if let startupChoice { return startupChoice }
    return robot.rawValue
  }
  var modelURL: URL? {
    Bundle.main.resourceURL.flatMap {
      ComparisonScan.modelURL(arguments: ["--robot", modelName], environment: nil,
        robots: $0.appendingPathComponent("robots"))
    }
  }
  func selectRobot(_ next: RobotProfile) {
    guard !running, robot != next else { return }
    clear()
    robot = next
    brushes.controls = modelURL.flatMap { try? BrushControls(url: $0) }
  }
  func example(_ name: String, in frameworks: URL? = Bundle.main.privateFrameworksURL) -> URL? {
    guard let file = frameworks?.appendingPathComponent(name),
      FileManager.default.isReadableFile(atPath: file.path) else { return nil }
    return file
  }
  /// The robot's "Map saving" for the next emulated run, as the phone app's
  /// setting would leave it on the data partition. Off unless the owner asks.
  @Published var mapSaving = false
  @Published var profile = LinuxProfile.services
  @Published var continuous = false
  @Published private(set) var log = [String]()
  @Published private(set) var mcuLog = [String]()   // "STM32 " prefixed lines from the run
  @Published private(set) var rawOutputURL: URL?
  private(set) var logRevision = 0
  private(set) var mcuLogRevision = 0
  @Published private(set) var counters = [String: String]()
  @Published private(set) var phase = "Ready"
  @Published private(set) var running = false
  @Published private(set) var paused = false {
    didSet { if paused != oldValue { effectiveSpeed = nil } }
  }
  @Published private(set) var effectiveSpeed: Double?
  @Published private(set) var syncLagging: Bool?
  @Published private(set) var syncGapMs: Double?

  /// Why the engine refused or ended the run, from its error line (for
  /// instance a start pose inside an obstacle of the scene's mesh), or why
  /// the app could not start it; nil otherwise. The window shows it.
  @Published var failure: String?

  /// Current robot world pose from POSE lines. nil when no run has reported one.
  @Published private(set) var livePose: (x: Double, y: Double, yaw: Double, rays: Int)?
  /// Trail of positions for explore mode track display.
  @Published private(set) var poseTrail = [CGPoint]()
  @Published private(set) var scanBeams = [Beam]()
  /// Nil until the board reports its scanner; a run without Linux never does.
  @Published private(set) var scanner: ScannerState?
  /// Ask the robot's own MCU, the one that runs in step with Linux, for every
  /// byte on USART1 and USART2, every SPI2 exchange, the IMU's data-ready line
  /// and the wheel encoder edges. Off, the run sends none of it. It follows
  /// `viewNeedsTrace` and `recordMCU`.
  @Published var traceMCU = false {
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
  @Published var recordMCU = false {
    didSet { traceMCU = viewNeedsTrace || recordMCU }
  }
  /// The spans of this run that were not recorded.
  @Published private(set) var traceGaps = TraceGaps()
  private var mcuNow: UInt64 { max(physics.latest?.ticks ?? 0, mcuRecording.all.last?.tick ?? 0) }
  /// The traced transfers of this run, newest two million at most.
  private(set) var mcuRecording: Recording
  init(trace: TraceLibrary? = TraceLibrary.bundled) {
    mcuRecording = LinuxRun.emptyRecording(trace)
    let process = ProcessInfo.processInfo
    startupChoice = ComparisonScan.modelChoice(arguments: process.arguments, environment: process.environment["SWEEPERSIM_ROBOT"])

  }
  /// Transfers received so far; changes whenever `mcuRecording` grew.
  @Published private(set) var mcuTransfers = 0

  private static func emptyRecording(_ trace: TraceLibrary?) -> Recording {
    let recording = Recording(api: trace)
    recording.limit = 2_000_000
    recording.wide = true
    return recording
  }
  /// The robot's own map, as its application believes it (`ROBOT_MAP_*`).
  @Published private(set) var robotMap = RobotMapModel() {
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
  /// Nil until the first LED_PWM line is received. NEVER sourced from Session.snapshot.
  @Published private(set) var liveLedPwmPct: Double?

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
    phase = "Ready"
    failure = nil
    livePose = nil
    poseTrail = []
    scanBeams = []
    scanner = nil
    mcuRecording = LinuxRun.emptyRecording(mcuRecording.api)
    mcuTransfers = 0
    traceGaps = TraceGaps()
    physics.clear()
    brushes.clear()
    liveLedPwmPct = nil
    robotMap = RobotMapModel()
  }

  private struct SetupError: LocalizedError {
    let errorDescription: String?
  }

  /// Describe the selected run: the scene chosen in the app (see
  /// `SceneLibrary`), as the engine reads it, and the images the app bundle
  /// recorded at build time.
  private func job(_ meta: Bundle, frameworks: URL) throws -> NativeRuntime.Job {
    guard let sceneFile = SceneLibrary.shared.current else {
      throw SetupError(errorDescription: "No scene is configured. Choose one with File ▸ Open Scene….")
    }
    let scene = try NativeRuntime.sceneCommand(
      library: frameworks.appendingPathComponent("libsweepersim_engine.dylib"), scene: sceneFile)
    return try job(
      scene: scene, frameworks: frameworks,
      root: meta.object(forInfoDictionaryKey: "AllwinnerR16LinuxRoot") as? String,
      firmware: meta.object(forInfoDictionaryKey: "FirmwareReference") as? String)
  }

  func job(scene: String, frameworks: URL, root: String?, firmware: String?) throws -> NativeRuntime.Job {
    switch executionMode {
    case .oem, .custom:
      let ap = executionMode == .custom ? apChoice : nil
      let mcu = executionMode == .custom ? mcuChoice : nil
      guard ap?.local == true || root?.isEmpty == false,
        mcu != nil || firmware?.isEmpty == false
      else { throw SetupError(errorDescription: "The selected board requires an OEM image path missing from the app bundle.") }
      return .board(NativeRuntime.Board(
        root: root ?? "", kernel: nil, firmware: firmware ?? "", sceneCommand: scene,
        unicornLibrary: frameworks.appendingPathComponent("libunicorn.2.dylib").path,
        shimDirectory: frameworks.path, ap: ap, mcu: mcu, robot: modelName,
        mapSaving: mapSaving && hasLinux))
    case .sil:
      let demo = example(robot.library, in: frameworks)
      let mcu = robot == .s50 ? (mcuLibrary ?? demo) : nil
      guard let nav = navigationLibrary ?? demo, nav.isFileURL,
        robot != .s50 || mcu?.isFileURL == true
      else { throw SetupError(errorDescription: "Choose a navigation library and, for the S50, an MCU library.") }
      return .plugins(mcu: mcu?.path, navigation: nav.path, sceneCommand: scene, seconds: 0, robot: modelName)
    }
  }

  func start() {
    guard !running else { return }
    let meta = Bundle.main
    guard let frameworks = meta.privateFrameworksURL else {
      clear()
      phase = "Bundle paths missing"
      return
    }
    do {
      let recordings = try Recordings.directory()
      launch(
        try job(meta, frameworks: frameworks),
        library: frameworks.appendingPathComponent("libsweepersim_engine.dylib"),
        recordings: recordings)
    } catch {
      clear()
      phase = "Error"
      failure = error.localizedDescription
      appendConsole([error.localizedDescription], mcu: [])
    }
  }

  /// Start one run from explicit locations. `start()` supplies the app
  /// bundle's; checks supply their own.
  func launch(_ job: NativeRuntime.Job, library: URL, recordings: URL) {
    guard !running else { return }
    clear()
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
      mcuRecording = LinuxRun.emptyRecording(trace)
      switch job {
      case .board, .plugins: archive = try TraceArchive(api: trace, recordings: recordings, recording: runtime)
      case .bench: archive = try TraceArchive(api: trace, recordings: recordings)
      }
      rawOutputURL = archive.url
    } catch {
      phase = "Error"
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
    phase = "Running"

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
      appendConsole(["The simulation cannot be started."], mcu: [])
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
            appendConsole(["Reading/archiving stdout: \(failure)"], mcu: [])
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
          phase = outputFailed ? "Output error" : (status != 0 ? "Error" : (stopping ? "Stopped" : "Test finished"))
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
    if failure == nil { failure = batch.engineError }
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
      mcuRecording.append(rows: batch.events)
      mcuTransfers = mcuRecording.total
    }
    if let pose = batch.pose {
      livePose = pose
      if batch.trailChanged { poseTrail = batch.trail }
      if phase == "Waiting for start (120 s)" { phase = "Exploring" }
    }
  }

  func togglePause() {
    guard let native, !stopping, nativeStatus == nil,
      native.send(paused ? "resume" : "pause")
    else { return }
    paused.toggle()
    phase = paused ? "Paused" : "Running"
  }

  func stop() {
    guard native != nil, !stopping, nativeStatus == nil else { return }
    stopping = true
    phase = "Stopping"
    // The output collector sends quit and retries it if the queue is full.
  }

  func sendRobotKey(_ key: String) {
    guard let native, !stopping, nativeStatus == nil, !key.isEmpty,
      !key.utf8.contains(where: { $0 == 0 || $0 == 10 || $0 == 13 })
    else { return }
    // SIL acknowledges a duration only. Keep the key of a successful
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

// MARK: - Paired consoles pane (Linux UART0 + STM32 USART1 side by side)

/// Embedded paired console pane — both log views share the same LinuxRun instance
/// so they follow the same live run, not an unrelated standalone session.
struct PairedConsolePane: View {
  @ObservedObject var run: LinuxRun
  @State private var input = ""

  private var canSend: Bool {
    run.hasBoard && run.running && !run.paused
  }

  private func sendInput() {
    guard canSend, !input.isEmpty else { return }
    run.sendUART0(input)
    input = ""
  }

  private func linuxLineColor(_ line: String) -> Color {
    if line.localizedCaseInsensitiveContains("fail") || line.contains("R16_ERROR")
      || line.hasPrefix("MCU_RESET")
    { return .orange }
    if line.hasPrefix("R16_OK") || line.hasPrefix("MCU_VERSION_OK")
      || line.contains("RoboController started")
    { return Color(red: 0.43, green: 0.91, blue: 0.72) }
    if line.hasPrefix("UART2") || line.hasPrefix("LDS_") { return .cyan }
    return .white.opacity(0.9)
  }

  private func mcuLineColor(_ line: String) -> Color {
    if line.localizedCaseInsensitiveContains("error") || line.localizedCaseInsensitiveContains("fail")
    { return .orange }
    if line.hasPrefix("OK") || line.hasPrefix("VERSION") { return Color(red: 0.43, green: 0.91, blue: 0.72) }
    if line.hasPrefix("LED_PWM") { return Color(red: 0.9, green: 0.85, blue: 0.5) }
    return Color(red: 0.55, green: 0.85, blue: 1.0)
  }

  var body: some View {
    HStack(spacing: 0) {
      // Left: Linux UART0
      VStack(alignment: .leading, spacing: 0) {
        HStack(spacing: 6) {
          Image(systemName: "terminal").foregroundStyle(Color(red: 0.43, green: 0.91, blue: 0.72))
          Text("Linux UART0").font(.system(size: 12, weight: .semibold)).foregroundStyle(.white)
          Spacer()
          if let url = run.rawOutputURL {
            Button {
              NSWorkspace.shared.activateFileViewerSelecting([url])
            } label: {
              Image(systemName: "doc.text")
            }
            .buttonStyle(.plain)
            .help("Full stdout/stderr archive: \(url.path)")
          }
          Text("R16 · \(run.log.count) lines").font(.system(size: 11)).foregroundStyle(.white.opacity(0.5))
        }.padding(.horizontal, 10).frame(height: 30)
          .background(Color(red: 0.07, green: 0.11, blue: 0.17))
        ScrollViewReader { reader in
          ScrollView {
            LazyVStack(alignment: .leading, spacing: 4) {
              if run.log.isEmpty {
                Text(run.running ? "Initializing Linux…" : "UART0 · Linux stdout")
                  .foregroundStyle(.white.opacity(0.45))
              }
              let lines = run.log
              let first = run.logRevision - lines.count
              ForEach(first..<run.logRevision, id: \.self) { i in
                let line = lines[i - first]
                Text(verbatim: line)
                  .foregroundStyle(linuxLineColor(line)).id(i)
              }
            }
            .textSelection(.enabled)
            .font(.system(size: 11, design: .monospaced))
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(10)
          }
          .background(Color(red: 0.055, green: 0.085, blue: 0.14))
          .onChange(of: run.logRevision) { _, revision in
            if revision > 0 { reader.scrollTo(revision - 1, anchor: .bottom) }
          }
        }
        HStack(spacing: 8) {
          TextField("UART0 command", text: $input)
            .textFieldStyle(.roundedBorder)
            .onSubmit { sendInput() }
          Button("Send") { sendInput() }
            .disabled(input.isEmpty)
        }
        .padding(10)
        .disabled(!canSend)
      }
      Divider()
      // Right: STM32 USART1
      VStack(alignment: .leading, spacing: 0) {
        HStack(spacing: 6) {
          Image(systemName: "cpu").foregroundStyle(Color(red: 0.55, green: 0.85, blue: 1.0))
          Text("STM32 USART1").font(.system(size: 12, weight: .semibold)).foregroundStyle(.white)
          Spacer()
          if run.traceMCU {
            // Transfers of the robot's own MCU, per channel, as they arrive.
            let _ = run.mcuTransfers
            let shown: [(Channel, String)] = [
              (.tx, "TX"), (.rx, "RX"), (.spi, "SPI"), (.drdy, "DRDY"), (.left, "PE9"),
              (.right, "PE11"),
            ]
            Text(shown.map { "\($1) \(run.mcuRecording.count($0))" }.joined(separator: " · "))
              .font(.system(size: 10, design: .monospaced)).foregroundStyle(.white.opacity(0.7))
              .lineLimit(1).help("Transfers recorded on USART2, SPI2, DRDY and encoders")
          }
          Toggle("MCU pins", isOn: $run.recordMCU).toggleStyle(.switch).controlSize(.mini)
            .font(.system(size: 11)).foregroundStyle(.white.opacity(0.7))
            .help("Record USART, SPI2, DRDY and encoders of the MCU running with Linux")
          Text("MCU · \(run.mcuLog.count) lines").font(.system(size: 11)).foregroundStyle(.white.opacity(0.5))
        }.padding(.horizontal, 10).frame(height: 30)
          .background(Color(red: 0.07, green: 0.10, blue: 0.19))
        ScrollViewReader { reader in
          ScrollView {
            LazyVStack(alignment: .leading, spacing: 4) {
              if run.mcuLog.isEmpty {
                Text(run.running ? "Waiting for MCU USART1 data…" : "USART1 · MCU stdout")
                  .foregroundStyle(.white.opacity(0.45))
              }
              let lines = run.mcuLog
              let first = run.mcuLogRevision - lines.count
              ForEach(first..<run.mcuLogRevision, id: \.self) { i in
                let line = lines[i - first]
                Text(verbatim: line)
                  .foregroundStyle(mcuLineColor(line)).id(i)
              }
            }
            .textSelection(.enabled)
            .font(.system(size: 11, design: .monospaced))
            .frame(maxWidth: .infinity, alignment: .leading)
            .padding(10)
          }
          .background(Color(red: 0.04, green: 0.07, blue: 0.16))
          .onChange(of: run.mcuLogRevision) { _, revision in
            if revision > 0 { reader.scrollTo(revision - 1, anchor: .bottom) }
          }
        }
      }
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
