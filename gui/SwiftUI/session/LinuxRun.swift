// SPDX-License-Identifier: Apache-2.0
import AppKit
import Observation
import SwiftUI

/// What the board last said about the scanner's turntable.
enum ScannerState: Equatable {
  case stopped
  case turning(rpm: Double)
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

private struct SetupError: LocalizedError {
  let errorDescription: String?
}

/// A run as the main thread holds it. The session itself belongs to the run's
/// threads: the main thread never touches it, nor waits for it.
private final class SessionLink: @unchecked Sendable {
  /// Set and dropped on the control queue only.
  var session: EngineSession?
  /// Why a command the run started with failed. The control queue's too.
  var failure: String?
}

/// An action that happens once, whoever asks first.
@MainActor private final class Once {
  private var action: (@MainActor () -> Void)?
  init(_ action: @escaping @MainActor () -> Void) { self.action = action }
  func call() {
    action?()
    action = nil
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
  /// Simulated seconds the run has reached.
  private(set) var virtualSeconds: Double?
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
  /// The robot's own map, as its application believes it.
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

  /// The lamp's brightness as this run's MCU drives it, percent; nil until it
  /// has been told.
  private(set) var liveLedPwmPct: Double?

  private var stopping = false
  /// The simulation runs on its own threads inside this process.
  @ObservationIgnored private var link: SessionLink?
  /// Where the engine is told and asked things, one at a time and in order.
  @ObservationIgnored private let control = DispatchQueue(label: "sweepersim.control", qos: .userInitiated)
  /// The states of the run in progress that change faster than the window is
  /// told; nil without one. Not published: the views that draw them read
  /// them at their own rate.
  private(set) var snapshots: Snapshots?
  let physics = PhysicsHistory()
  let robotLive = RobotLive()
  let brushes = BrushLayer()
  /// Only the Linux board has a serial console to type into.
  private var boardRun = false
  /// Counts the runs, so that samples of two are never taken for one.
  private var runs: UInt32 = 0
  /// Set by the window while the MCU's registers are on screen.
  var viewNeedsRegisters = true {
    didSet { snapshots?.wantsRegisters = viewNeedsRegisters }
  }

  func clear() {
    log = []
    mcuLog = []
    logRevision = 0
    mcuLogRevision = 0
    if !running {
      rawOutputURL = nil
    }
    virtualSeconds = nil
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
    benchRequest = nil
  }

  // MARK: MCU bench

  /// The MCU's whole state as the bench last told it; it stays after Stop.
  private(set) var bench: BenchState?
  /// What a running bench is waiting for, if it runs until something.
  private(set) var benchUntil: BenchGoal?
  /// A run or a step is in flight.
  private(set) var benchBusy = false
  /// Emulated time per real time of a running bench, as far as the Mac keeps up.
  var benchSpeed = 1.0 {
    didSet {
      guard benchSpeed != oldValue, isBenchRun else { return }
      send(.pace(benchSpeed))
      effectiveSpeed = nil
    }
  }
  private var benchRequest: (request: SessionRequest, library: URL)?
  /// The ticks a step is to bring the bench to.
  private var benchStepEnd: UInt64?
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
    send(.pace(benchSpeed))
    send(goal.map { .runUntil($0) } ?? .resume)
  }

  /// A bench pauses by itself where it was to run until. The mark may be of
  /// an earlier pause, so the engine is asked how it stands now.
  private func benchPaused() {
    guard !paused else { return }
    let link = link
    send(.info, reply: { [self] reply in
      guard self.link === link, !paused, reply.state != "running" else { return }
      paused = true
      phase = L.phasePaused
      benchUntil = nil
      awake.hold(false)
      arrive(at: reply.ns)
    })
  }

  /// A step, or a run that was paused, is over when the state at `ns` is here.
  private func arrive(at ns: UInt64) {
    benchStepEnd = mcuTicks(ns: ns)
    finishStep()
  }

  private func pauseBench() {
    paused = true
    phase = L.phasePaused
    benchUntil = nil
    let link = link
    send(.pause, reply: { [self] reply in
      guard self.link === link, paused else { return }
      awake.hold(false)
      arrive(at: reply.ns)
    })
  }

  func stepBench(_ ticks: UInt64) {
    guard isBenchRun, running, paused, !benchBusy, bench != nil else { return }
    benchBusy = true
    send(.step(ns: ticks * 1_000 / 72)) { [self] reply in
      arrive(at: reply.ns)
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
    send(.place(pose), refused: { [self] in failure = $0 })
  }

  /// The MCU alone as it stands now.
  private func receive(bench state: BenchState) {
    let first = bench == nil
    bench = state
    if first {
      // A refused start leaves the bench without a scene, and says why.
      if let refusal = state.why {
        failure = refusal
        benchHouse = false
      }
      phase = L.phasePaused
      benchBusy = false
    }
    if state.moves {
      if livePose.map({ $0 != state.pose }) ?? true { livePose = state.pose }
      let next: ScannerState? = state.scannerRPM.map { .turning(rpm: $0) }
      if scanner != next { scanner = next }
    }
    if liveLedPwmPct != state.ledPwmPct { liveLedPwmPct = state.ledPwmPct }
    virtualSeconds = Double(state.ticks) / 72e6
    finishStep()
    if !first && state.halted { failBench(state.why ?? L.errorLiveStream) }
  }

  private func failBench(_ message: String) {
    failure = message
    endBench(L.phaseError)
  }

  private func endBench(_ final: String) {
    send(.stop, refused: { _ in })
    drop(link)
    link = nil
    isBenchRun = false
    benchUntil = nil
    benchBusy = false
    benchStepEnd = nil
    snapshots = nil
    awake.hold(false)
    paused = false
    running = false
    effectiveSpeed = nil
    phase = final
  }

  // MARK: Commands to the engine

  /// Whether the run takes commands.
  private var commandable: Bool { link != nil && !stopping }

  /// Tell the engine `command`, after what it was told before. `reply` and
  /// `refused` come back on the main thread while the run is still this one;
  /// without `refused` a refusal is shown.
  private func send(
    _ command: SessionCommand, reply: (@MainActor (SessionReply) -> Void)? = nil,
    refused: (@MainActor (String) -> Void)? = nil
  ) {
    guard let link else { return }
    let snapshots = snapshots
    control.async { [weak self] in
      // A run that did not open has said why.
      guard let session = link.session else { return }
      let result = Result { try session.command(command) }
      snapshots?.hurry()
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

  /// Let the session go, where waiting for its end does no harm.
  private func drop(_ link: SessionLink?) {
    guard let link else { return }
    control.async { link.session = nil }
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
    let recording: URL?
    let snapshots: Snapshots
  }

  /// Start one run from explicit locations. `start()` supplies the app
  /// bundle's; checks supply their own. Returns at once: the engine opens and
  /// loads on the control queue.
  func launch(_ request: SessionRequest, library: URL, recordings: URL? = nil) {
    guard !running else { return }
    clear()
    readRobot()
    stopping = false
    runs += 1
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
    let samples = brushes.samples
    control.async { [weak self, first] in
      var files: RunRecording?
      do {
        let runtime = try NativeRuntime.open(library: library)
        guard let trace = TraceLibrary.load(library) else { throw CocoaError(.executableLink) }
        if !bench { files = try RunRecording(in: try recordings ?? Recordings.directory()) }
        let snapshots = Snapshots(runtime: runtime, brushes: samples)
        let session = try EngineSession(runtime, configuration: request.configuration(pace: pace, record: files))
        files?.close()
        link.session = session
        let opened = Opened(session: session, api: trace, recording: files?.events, snapshots: snapshots)
        DispatchQueue.main.async {
          MainActor.assumeIsolated { self?.opened(opened, link: link, library: library) }
        }
        for command in first { try session.command(command) }
      } catch {
        let message = error.localizedDescription
        if let session = link.session {
          // The reader of the run ends the recording and says why.
          link.failure = message
          _ = try? session.command(.stop)
          link.session = nil
        } else {
          files?.discard()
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
    snapshots = nil
    robotLive.attach(nil)
    phase = L.phaseError
    failure = message
    appendConsole([message], mcu: [])
  }

  private func opened(_ opened: Opened, link: SessionLink, library: URL) {
    guard self.link === link else { return }
    physics.attach(library: library)
    snapshots = opened.snapshots
    opened.snapshots.wantsRegisters = viewNeedsRegisters
    rawOutputURL = opened.recording
    recording = LinuxRun.emptyRecording(opened.api)
    if !isBenchRun {
      robotLive.attach(opened.snapshots)
      brushes.attach(physics.shared)
    }
    read(opened.session, opened.snapshots, link: link)
  }

  /// The run's rows, read on a thread of their own and taken from there.
  private func read(_ session: EngineSession, _ snapshots: Snapshots, link: SessionLink) {
    let control = control
    var reader = RunReader(session: session, snapshots: snapshots, translation: RunTranslation(run: runs))
    let thread = Thread { [weak self] in
      reader.read {
        // Once nothing more comes, ask how the run did.
        control.sync {
          let reply = Result { try session.command(.stop) }
          if let refused = link.failure { return .failure(SetupError(errorDescription: refused)) }
          return reply
        }
      } show: { [weak self] update in
        guard let self, self.link === link else { return }
        self.apply(update)
      }
    }
    thread.name = "sweepersim-rows"
    thread.qualityOfService = .userInitiated
    thread.start()
  }

  /// Why the run did not end well, nil when it did.
  private static func problem(_ result: Result<SessionReply, Error>) -> String? {
    switch result {
    case .success(let reply): reply.error
    case .failure(let error): error.localizedDescription
    }
  }

  private func finish(_ result: Result<SessionReply, Error>, readFailed: Bool) {
    if isBenchRun {
      if let problem = Self.problem(result) { failBench(problem) }
      return
    }
    let problem = Self.problem(result)
    if let problem {
      if failure == nil { failure = problem }
      appendConsole([problem], mcu: [])
    }
    // A run that stopped and still has an error could not be recorded whole.
    var outputFailed = readFailed
    if case .success(let reply) = result, reply.error != nil, reply.state == "stopped" { outputFailed = true }
    drop(link)
    link = nil
    snapshots = nil
    robotLive.attach(nil)
    awake.hold(false)
    paused = false
    running = false
    phase = outputFailed ? L.phaseOutputError
      : (problem != nil ? L.phaseError : (stopping ? L.phaseStopped : L.phaseFinished))
  }

  private func appendConsole(_ linux: [String], mcu: [String],
    linuxTotal: Int? = nil, mcuTotal: Int? = nil
  ) {
    let limit = ConsoleWindow.limit
    if !linux.isEmpty {
      logRevision += linuxTotal ?? linux.count
      log = Array(log.suffix(max(0, limit - linux.count))) + Array(linux.suffix(limit))
    }
    if !mcu.isEmpty {
      mcuLogRevision += mcuTotal ?? mcu.count
      mcuLog = Array(mcuLog.suffix(max(0, limit - mcu.count))) + Array(mcu.suffix(limit))
    }
  }

  /// Show what the run's reader hands over.
  func apply(_ update: RunUpdate) {
    appendConsole(update.linux.lines, mcu: update.mcu.lines,
      linuxTotal: update.linux.total, mcuTotal: update.mcu.total)
    physics.append(update.physics, lost: update.lost)
    brushes.collect(physics)
    // Only the emulated board takes a key at its own time; a library's keys
    // are those the window sent.
    if boardRun {
      for key in update.keys where key.taken {
        if let request = BrushRequest(channel: key.id) { brushes.request(request) }
      }
    }
    if let span = update.transfersLost {
      traceGaps.stop(at: span.from)
      traceGaps.start(at: span.to)
    }
    if !update.transfers.isEmpty {
      recording.append(rows: update.transfers)
      mcuTransfers = recording.total
    }
    if let beams = update.beams {
      scanBeams = beams
      if isBenchRun { recording.scan.setBeams(beams, preview: update.previewScan) }
    }
    if let led = update.led, liveLedPwmPct != led { liveLedPwmPct = led }
    if let scanner = update.scanner, scanner != self.scanner { self.scanner = scanner }
    if let map = update.map, map != robotMap { robotMap = map }
    if let progress = update.progress {
      let flags = progress.flags
      virtualSeconds = Double(progress.ns) / 1e9
      let gap = flags & SWEEPERSIM_PROGRESS_GAP != 0
      syncGapMs = gap ? progress.gap_ms : nil
      syncLagging = gap ? flags & SWEEPERSIM_PROGRESS_LAGGING != 0 : nil
      effectiveSpeed = paused || flags & SWEEPERSIM_PROGRESS_SPEED == 0 ? nil : progress.speed
    }
    if let trail = update.trail { poseTrail = trail }
    if let row = update.pose, !isBenchRun {
      let pose = (x: row.x, y: row.y, yaw: row.yaw)
      if livePose.map({ $0 != pose }) ?? true { livePose = pose }
    }
    if let state = update.bench, isBenchRun { receive(bench: state) }
    if update.paused && isBenchRun { benchPaused() }
    if let problem = update.failure { appendConsole([L.errorOutput(detail: problem)], mcu: []) }
    if let ended = update.ended { finish(ended, readFailed: update.failure != nil) }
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

  /// Stop the run for good, and call `closed` once the engine has closed its
  /// files, or after `limit` seconds. It comes on the main thread, also while
  /// AppKit waits there for the answer to a quit; nothing waits for it.
  func shutDown(within limit: TimeInterval, _ closed: @escaping @MainActor () -> Void) {
    stop()
    let answer = Once(closed)
    let timer = Timer(timeInterval: limit, repeats: false) { _ in MainActor.assumeIsolated { answer.call() } }
    RunLoop.main.add(timer, forMode: .common)
    // Behind everything the engine has been told, the stop last.
    control.async {
      CFRunLoopPerformBlock(CFRunLoopGetMain(), CFRunLoopMode.commonModes.rawValue) {
        MainActor.assumeIsolated { answer.call() }
      }
      CFRunLoopWakeUp(CFRunLoopGetMain())
    }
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
