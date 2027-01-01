// SPDX-License-Identifier: Apache-2.0
import AppKit
import Observation
import SwiftUI

/// What the board last said about the scanner's turntable.
enum ScannerState: Equatable {
  case stopped
  case turning(rpm: Double)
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
/// The run itself is the session of the app's library (`AppHandle`); this is
/// its observable face. Its state is declared here; only `RobotRun`, in this
/// file and in `RobotRun+*.swift`, changes it.
@MainActor @Observable
final class RobotRun {
  /// The choices for the next run, as the session screen left them.
  private(set) var chosen: RunChoice
  private(set) var robot: RobotChoice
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
    guard let file = nextRobotFile else { return }
    await Task.detached { _ = try? RobotCatalog.reread(file) }.value
  }
  /// Read the description of the user's own at `path`, off the thread that
  /// draws: for the window's figures and for the library's form, which would
  /// otherwise read it when it is chosen. Why it cannot be read, else nil.
  func readDescription(_ path: String) async -> String? {
    let job = handle.job(["read_robot": path])
    return await Task.detached { () -> String? in
      _ = try? RobotCatalog.reread(path)
      if case .failure(let why) = job?.result() { return why.localizedDescription }
      return nil
    }.value
  }
  /// Take the choices the session screen has applied. A run that is shown keeps
  /// its own until the next one is there, so that it stays if that one fails.
  func takeChoice() {
    guard !running, shownRun == 0, nextChoice != chosen else { return }
    lastStart = nil
    adoptChoice()
  }
  /// The choices a start would take now.
  var nextChoice: RunChoice { handle.read(RunChoice.self, "chosen") ?? chosen }
  /// The file of the robot a start would take, if it is the user's own.
  var nextRobotFile: String? {
    let next = nextChoice.robot
    return RobotRecord.named(next) == nil ? next : nil
  }
  func adoptChoice() {
    let next = nextChoice
    guard next != chosen else { return }
    let robotChanged = next.robot != chosen.robot
    chosen = next
    if robotChanged {
      robot = .resolve(next.robot)
      readRobot()
    }
  }
  /// The session screen's draft, as it is to be drawn.
  var form: SetupForm? { handle.read(SetupForm.self, "form") }
  /// Change it (`app.h`: "form"); the sentence of a refusal is thrown.
  func changeForm(_ change: Any) throws { try handle.act(["form": change]) }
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

  /// Simulated seconds the run has reached.
  var virtualSeconds: Double?
  var phase = L.phaseReady
  /// Which engine runs, in a run whose processor could be run either way.
  var engine: String?
  var running = false
  var paused = false
  var effectiveSpeed: Double?
  /// What the run in progress, or the last one, takes; nil before the first.
  var controls: RunControls?
  /// The speed the run goes at: 1× where it takes no other.
  var askedSpeed: Double { controls?.pace == false ? 1 : speed }
  /// Emulated time per real time asked of a run, as far as the computer keeps
  /// up.
  var speed = 1.0 {
    didSet {
      guard speed != oldValue, let index = SharedData.speeds.firstIndex(of: speed) else { return }
      tell(["speed": index])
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
  /// The point cloud is shown: only then is it read.
  var wantsCloud = false {
    didSet { if wantsCloud != oldValue { tellWants() } }
  }
  /// Drop what was read: a point of one scene has no meaning in another.
  func clearCloud() { cloud.clear() }
  /// Set while the power page of the details window is on screen.
  var wantsPower = false {
    didSet { if wantsPower != oldValue { tellWants() } }
  }
  /// Nil until the board reports its scanner; a run without Linux never does.
  var scanner: ScannerState?
  /// Set by the window while a view that draws the MCU's transfers is on
  /// screen: the run is asked for them only then.
  var viewNeedsTrace = false {
    didSet { if viewNeedsTrace != oldValue { tellWants() } }
  }
  /// The spans of this run that hold no transfers.
  var traceGaps = TraceGaps()
  /// Transfers received so far; changes whenever the lists grew.
  var mcuTransfers = 0

  /// The newest `limit` transfers of a channel up to a tick, and how many
  /// there are up to it.
  func transfers(_ channel: Channel, upTo tick: UInt64, limit: Int) -> (rows: ArraySlice<Transfer>, upto: Int) {
    // Reading follows the recording as it grows.
    _ = (mcuTransfers, traceGaps)
    guard shownRun != 0 else { return ([], 0) }
    let taken = handle.transfers(channel.rawValue, upTo: tick, limit: limit)
    let first = taken.upto - taken.rows.count
    let rows = taken.rows.enumerated().map { i, row in
      Transfer(
        id: (first + i) * Int(SWEEPERSIM_APP_CHANNELS) + channel.rawValue, tick: row.tick, channel: channel,
        a: UInt8(truncatingIfNeeded: row.value), b: UInt8(truncatingIfNeeded: row.reply))
    }
    return (rows[...], taken.upto)
  }
  /// The transfers of a channel from one tick through another, and the one
  /// before them.
  func transfers(_ channel: Channel, from: UInt64, through: UInt64) -> (before: Transfer?, rows: ArraySlice<Transfer>) {
    let earlier = from == 0 ? 0 : transfers(channel, upTo: from - 1, limit: 0).upto
    let count = transfers(channel, upTo: through, limit: 0).upto - earlier
    let rows = transfers(channel, upTo: through, limit: count + min(earlier, 1)).rows
    return earlier == 0 ? (nil, rows) : (rows.first, rows.dropFirst())
  }
  /// The tick of the newest transfer, 0 with none.
  var newestTransferTick: UInt64 {
    Channel.allCases.compactMap { transfers($0, upTo: .max, limit: 1).rows.last?.tick }.max() ?? 0
  }
  /// The robot's own map, as its application believes it.
  var robotMap = RobotMapModel() {
    didSet { robotMapRevision += 1 }
  }
  /// The scene also needs pose, fit and path-only changes, including a new run.
  private(set) var robotMapRevision = 0
  /// The commands of the robot's phone app that this run takes.
  var commands: [PhoneCommand] = []
  /// The run has an MCU console: a processor's, or a link's.
  var runHasMcuConsole = false

  /// The lamp's brightness as this run's MCU drives it, percent; nil until it
  /// has been told.
  var liveLedPwmPct: Double?

  var stopping = false
  /// A step of a run of a whole robot is under way.
  var stepping = false
  /// Where the scene reads the true place while the run goes on.
  var truePlace: (any TruePlace)?
  /// Where the scene reads the soft bodies while the run goes on.
  var softReader: SoftSkinFeed?
  let physics = PhysicsHistory()
  let robotLive = RobotLive()
  let brushes = BrushLayer()

  // MARK: MCU bench

  /// The MCU's whole state as the bench last told it; it stays after Stop.
  var bench: BenchState?
  /// What a running bench is waiting for, if it runs until something.
  var benchUntil: BenchGoal?
  /// A run or a step is in flight.
  var benchBusy = false
  var benchHouse = false
  var isBenchRun = false

  // MARK: The session

  @ObservationIgnored let handle: AppHandle
  @ObservationIgnored var watch: TruthWatch?
  @ObservationIgnored let softSkin = SoftSkinFeed()
  @ObservationIgnored var poller: Timer?
  /// The window is to show the scene of the run.
  @ObservationIgnored var showsScene: (@MainActor (URL) -> Void)?
  /// A run is shown, going or ended.
  var hasRun: Bool { shownRun != 0 }
  /// A quit waits for the run's files.
  @ObservationIgnored var whenClosed: (@MainActor () -> Void)?
  /// The state the last poll gave.
  @ObservationIgnored var last = sweepersim_app_state()
  /// The run whose rows are shown, 0 for none, and one that is not to be shown
  /// any more.
  @ObservationIgnored var shownRun: UInt64 = 0
  @ObservationIgnored var staleRun: UInt64 = 0
  /// A start was asked and its run is not there yet.
  @ObservationIgnored var launching = false
  /// The run ends so that it can start over.
  @ObservationIgnored var resetting = false
  /// What has been taken of the shown run, to compare with the state.
  @ObservationIgnored var taken = sweepersim_app_state()
  /// The cloud's list that is being read, and how many of its points were.
  @ObservationIgnored var cloudList: UInt64 = 0
  @ObservationIgnored var cloudRead = 0
  /// When the values that change often were last taken.
  @ObservationIgnored var takenAt = 0.0
  /// The sentence of the run that was last shown or was asked to close.
  @ObservationIgnored var toldFault = ""
  /// How the last run was started: a reset is offered.
  var lastStart: (bench: Bool, records: Bool)?
  let awake = Awake()

  /// Open the run of the app: the robot of `--robot`, else the one last chosen.
  static func open(
    bundled: BundledImages = BundledImages(bundle: .main), places: AppPlaces? = nil
  ) async throws -> RobotRun {
    let process = ProcessInfo.processInfo
    let named = RobotCatalog.modelChoice(
      arguments: process.arguments, environment: process.environment["SWEEPERSIM_ROBOT"])
    let handle = try await AppHandle.open(try places ?? .current(), robot: named, bundled: bundled)
    guard let chosen = handle.read(RunChoice.self, "chosen") else {
      throw AppRefusal(L.errorIncompleteApp)
    }
    // A description of the user's own is read off the thread that draws.
    await Task.detached { _ = try? RobotCatalog.robot(chosen.robot) }.value
    return RobotRun(handle: handle, chosen: chosen)
  }

  private init(handle: AppHandle, chosen: RunChoice) {
    self.handle = handle
    self.chosen = chosen
    robot = .resolve(chosen.robot)
    geometry = RobotCatalog.geometry(of: chosen.robot)
    opened()
  }

  /// Forget what is shown of the run.
  func clear() {
    if shownRun != 0 { staleRun = shownRun }
    shownRun = 0
    taken = sweepersim_app_state()
    toldFault = ""
    linuxConsole = ShownConsole()
    mcuConsole = ShownConsole()
    changedParts = [:]
    commands = []
    runHasMcuConsole = false
    if !running {
      rawOutputURL = nil
      telemetryURL = nil
    }
    recordsPower = false
    counters = [:]
    virtualSeconds = nil
    syncLagging = nil
    syncGapMs = nil
    effectiveSpeed = nil
    controls = nil
    lastStart = nil
    stepping = false
    phase = L.phaseReady
    engine = nil
    failure = nil
    livePose = nil
    poseTrail = []
    scanBeams = []
    clearCloud()
    scanner = nil
    mcuTransfers = 0
    traceGaps = TraceGaps()
    physics.clear()
    brushes.clear()
    softSkin.clear()
    liveLedPwmPct = nil
    robotMap = RobotMapModel()
    bench = nil
  }
}
