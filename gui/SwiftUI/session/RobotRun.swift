// SPDX-License-Identifier: Apache-2.0
import AppKit
import Observation
import SwiftUI

/// What the board last said about the scanner's turntable.
enum ScannerState: Equatable {
  case stopped
  case turning(rpm: Double)
}

/// A run as the main thread holds it. The session itself belongs to the run's
/// threads: the main thread never touches it, nor waits for it.
final class SessionLink: @unchecked Sendable {
  /// Set and dropped on the control queue only.
  var session: EngineSession?

  private let lock = NSLock()
  private var loading: EngineSession?

  /// The session whose start the control queue is in, for a Stop to reach
  /// beside it: a library or a worker may never answer the start.
  var starting: EngineSession? {
    get { lock.withLock { loading } }
    set { lock.withLock { loading = newValue } }
  }

  /// Stop a start that is under way, without waiting for it.
  func stopBeside() {
    guard let session = starting else { return }
    DispatchQueue.global(qos: .userInitiated).async { _ = try? session.command(.stop) }
  }
}

/// Which of speed and Step a run takes, as the engine says.
struct RunControls: Equatable {
  var pace: Bool
  var step: Bool
}

/// The run the window shows: the chosen robot, what its current or last run has
/// told, and what the window can tell it. It runs a whole robot, with the
/// emulated board or firmware libraries, or its MCU alone (the bench).
///
/// Its state is declared here; only `RobotRun` itself, in this file and in
/// `RobotRun+*.swift`, changes it.
@MainActor @Observable
final class RobotRun {
  /// The robot and its processors, as the session screen left them.
  var setup: SessionSetup
  let bundled: BundledImages
  var robot: RobotChoice { setup.robot }
  /// The channel that feeds it, as this run names it.
  var mcuChannel: String?
  /// The parts put on or taken off since the run started, by id.
  var changedParts: [String: Bool] = [:]
  /// Why a mesh file of a robot that was drawn is not, until it is read.
  var meshFault: String?
  /// The names of the chosen robot's channels, with what they were made from.
  @ObservationIgnored var namedChannels: (board: [String: String], lidar: Bool, names: ChannelNames)?
  @ObservationIgnored private var toldFaults = [String: String]()
  /// `robot` was read for drawing: each reason is told once.
  func drew(_ robot: String, meshFault fault: String?) {
    guard toldFaults[robot] != fault else { return }
    toldFaults[robot] = fault
    if let fault { meshFault = fault }
  }
  /// The drawn figures of the chosen robot, taken when it is chosen and again
  /// for every session.
  private(set) var geometry: Result<RobotGeometry, Error>
  /// Counts those readings, so that what was built from one is built again.
  private(set) var robotReadings = 0
  func readRobot() {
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
    lastRequest = nil
    setup = next
    if robotChanged { readRobot() }
  }
  var linuxConsole = ShownConsole()
  var mcuConsole = ShownConsole()
  /// The lines of the Linux console and of the MCU's service terminal, and how
  /// many each has had.
  var log: [String] { linuxConsole.lines }
  var mcuLog: [String] { mcuConsole.lines }
  var logRevision: Int { linuxConsole.total }
  var mcuLogRevision: Int { mcuConsole.total }
  var rawOutputURL: URL?
  /// The run's telemetry file, and whether the electrical channels are in it.
  var telemetryURL: URL?
  var recordsPower = false
  @ObservationIgnored var counters = [String: UInt64]()
  /// The last row and truth of a run that has ended.
  @ObservationIgnored var lastRow: sweepersim_live_v1?
  @ObservationIgnored var lastTruth: BrushTruth?

  /// Simulated seconds the run has reached.
  var virtualSeconds: Double?
  var phase = L.phaseReady
  var running = false
  var paused = false {
    didSet { if paused != oldValue { effectiveSpeed = nil } }
  }
  var effectiveSpeed: Double?
  /// What the run in progress, or the last one, takes; nil before the first.
  var controls: RunControls?
  /// The speed the run goes at: 1× where it takes no other.
  var askedSpeed: Double { controls?.pace == false ? 1 : speed }
  /// Emulated time per real time asked of a run, as far as the computer keeps
  /// up; 0 is as fast as it goes.
  var speed = 1.0 {
    didSet {
      guard speed != oldValue, controls?.pace == true, commandable else { return }
      send(.pace(speed))
      effectiveSpeed = nil
    }
  }
  var syncLagging: Bool?
  var syncGapMs: Double?

  /// Why the engine refused or ended the run, from its error line (for
  /// instance a start pose inside an obstacle of the scene's mesh), or why
  /// the app could not start it; nil otherwise. The window shows it.
  var failure: String?

  /// Where the robot truly is. nil when no run has reported it.
  var livePose: (x: Double, y: Double, yaw: Double)? {
    didSet { if hasPose != (livePose != nil) { hasPose = livePose != nil } }
  }
  /// Whether there is a pose, for a view that does not show where.
  private(set) var hasPose = false
  /// Trail of positions for explore mode track display.
  var poseTrail = [CGPoint]()
  var scanBeams = [Beam]() {
    didSet { if scanBeamCount != scanBeams.count { scanBeamCount = scanBeams.count } }
  }
  private(set) var scanBeamCount = 0
  /// Every place the scanner's light has come back from in the run, as far as
  /// it has been read.
  var cloud = PointCloud()
  /// The point cloud is shown: only then is it read while the run goes on.
  var wantsCloud = false {
    didSet {
      guard wantsCloud != oldValue else { return }
      snapshots?.wantsCloud = wantsCloud
      // Wakes the reader of a paused run.
      if wantsCloud { send(.info) }
    }
  }
  /// Drop what was read: a point of one scene has no meaning in another.
  func clearCloud() { cloud.clear() }
  /// Nil until the board reports its scanner; a run without Linux never does.
  var scanner: ScannerState?
  /// Ask the robot's own MCU, the one that runs in step with Linux, for every
  /// byte on USART1 and USART2, every SPI2 exchange, the IMU's data-ready line
  /// and the wheel encoder edges. Off, the run sends none of it. It follows
  /// `viewNeedsTrace`.
  var traceMCU = false {
    didSet {
      guard traceMCU != oldValue, !isBenchRun, commandable else { return }
      if traceMCU { traceGaps.start(at: mcuNow) } else { traceGaps.stop(at: mcuNow) }
      send(.trace(traceMCU))
    }
  }
  /// Set by the window while a view that draws the MCU's transfers is on screen.
  var viewNeedsTrace = false {
    didSet { traceMCU = viewNeedsTrace }
  }
  /// The spans of this run that were not recorded.
  var traceGaps = TraceGaps()
  var mcuNow: UInt64 { max(physics.latest?.ticks ?? 0, recording.newestTick) }
  /// The traced transfers of this run, newest two million at most. Reading them
  /// makes the reader follow the recording as it grows.
  var mcuRecording: Recording {
    _ = mcuTransfers
    return recording
  }
  @ObservationIgnored var recording: Recording
  /// The newest `limit` transfers of a channel up to a tick, and how many
  /// there are up to it.
  func transfers(_ channel: Channel, upTo tick: UInt64, limit: Int) -> (rows: ArraySlice<Transfer>, upto: Int) {
    mcuRecording.transfers(channel, upTo: tick, limit: limit)
  }
  /// The transfers of a channel from one tick through another, and the one
  /// before them.
  func transfers(_ channel: Channel, from: UInt64, through: UInt64) -> (before: Transfer?, rows: ArraySlice<Transfer>) {
    let earlier = from == 0 ? 0 : transfers(channel, upTo: from - 1, limit: 0).upto
    let count = transfers(channel, upTo: through, limit: 0).upto - earlier
    let rows = transfers(channel, upTo: through, limit: count + min(earlier, 1)).rows
    return earlier == 0 ? (nil, rows) : (rows.first, rows.dropFirst())
  }
  /// The IMU reads so far, zero unless the run was recorded throughout. Reading
  /// it follows nothing: it is for a view that the live sample rebuilds.
  var imuReads: Int { traceGaps.isEmpty ? recording.count(.drdy) : 0 }
  init(trace: TraceLibrary? = TraceLibrary.bundled, bundled: BundledImages = BundledImages(bundle: .main)) {
    recording = RobotRun.emptyRecording(trace)
    self.bundled = bundled
    let process = ProcessInfo.processInfo
    let choice = RobotCatalog.modelChoice(
      arguments: process.arguments, environment: process.environment["SWEEPERSIM_ROBOT"])
    let first = SessionSetup(robot: .resolve(choice), bundled: bundled)
    setup = first
    geometry = RobotCatalog.geometry(of: first.robot.value)
  }
  /// Transfers received so far; changes whenever `mcuRecording` grew.
  var mcuTransfers = 0

  static func emptyRecording(_ trace: TraceLibrary?) -> Recording {
    let recording = Recording(api: trace)
    recording.limit = 2_000_000
    recording.wide = true
    return recording
  }
  /// The robot's own map, as its application believes it.
  var robotMap = RobotMapModel() {
    didSet { robotMapRevision += 1 }
  }
  /// The scene also needs pose, fit and path-only changes, including a new run.
  private(set) var robotMapRevision = 0
  /// The commands of the robot's phone app that this run takes.
  var commands: [PhoneCommand] = []

  /// The lamp's brightness as this run's MCU drives it, percent; nil until it
  /// has been told.
  var liveLedPwmPct: Double?

  var stopping = false
  /// The simulation runs on its own threads inside this process.
  @ObservationIgnored var link: SessionLink?
  /// Where the engine is told and asked things, one at a time and in order.
  @ObservationIgnored let control = DispatchQueue(label: "sweepersim.control", qos: .userInitiated)
  /// The states of the run in progress that change faster than the window is
  /// told; nil without one. Not published: the views that draw them read
  /// them at their own rate.
  var snapshots: Snapshots?
  let physics = PhysicsHistory()
  let robotLive = RobotLive()
  let brushes = BrushLayer()
  /// Only the Linux board has a serial console to type into.
  var boardRun = false
  /// Counts the runs, so that samples of two are never taken for one.
  var runs: UInt32 = 0

  func clear() {
    linuxConsole = ShownConsole()
    mcuConsole = ShownConsole()
    changedParts = [:]
    commands = []
    mcuChannel = nil
    if !running {
      rawOutputURL = nil
      telemetryURL = nil
    }
    recordsPower = false
    counters = [:]
    (lastRow, lastTruth) = (nil, nil)
    virtualSeconds = nil
    syncLagging = nil
    syncGapMs = nil
    effectiveSpeed = nil
    controls = nil
    lastRequest = nil
    stepping = false
    phase = L.phaseReady
    failure = nil
    livePose = nil
    poseTrail = []
    scanBeams = []
    clearCloud()
    scanner = nil
    recording = RobotRun.emptyRecording(recording.api)
    mcuTransfers = 0
    traceGaps = TraceGaps()
    physics.clear()
    brushes.clear()
    liveLedPwmPct = nil
    robotMap = RobotMapModel()
    bench = nil
  }

  // MARK: MCU bench

  /// The MCU's whole state as the bench last told it; it stays after Stop.
  var bench: BenchState?
  /// What a running bench is waiting for, if it runs until something.
  var benchUntil: BenchGoal?
  /// A run or a step is in flight.
  var benchBusy = false
  /// The ticks a step is to bring the bench to.
  var benchStepEnd: UInt64?
  var benchHouse = false
  var isBenchRun = false
  let awake = Awake()

  // MARK: Step and reset

  /// A step of a run of a whole robot is in flight.
  var stepping = false
  /// What the last run was started with, for a reset.
  var lastRequest: (request: SessionRequest, library: URL, recordings: URL?)?
  /// The run ends so that it can start over.
  var resetting = false}
