// SPDX-License-Identifier: Apache-2.0
import AppKit

private struct SetupError: LocalizedError {
  let errorDescription: String?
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

/// The life of a run: its start, its rows' reader, its end and a reset.
extension RobotRun {
  /// How often the board publishes the robot's map, in virtual seconds. Asked
  /// before the first tick.
  private static let robotMapPeriod = 2.0

  var canReset: Bool { lastRequest != nil }

  /// Cold start: the same request, from reset. A recording of the user's own is
  /// not written again, so the next run records where runs are recorded.
  func reset() {
    guard let last = lastRequest else { return }
    if isBenchRun { endBench(L.phaseStopped) }
    guard running else { return relaunch(last) }
    stop()
    resetting = true
  }

  private func relaunch(_ last: (request: SessionRequest, library: URL, recordings: URL?)) {
    var request = last.request
    request.record = nil
    launch(request, library: last.library, recordings: last.recordings)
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
      launch(try request(), library: frameworks.appendingPathComponent("libsweepersim_mac.dylib"))
      // A recording file is one run's: the next one records where runs do.
      setup.record = nil
    } catch {
      clear()
      phase = L.phaseError
      failure = error.localizedDescription
      linuxConsole.append([error.localizedDescription])
    }
  }

  /// What the run's thread brings back once its session stands.
  private struct Opened: @unchecked Sendable {
    let session: EngineSession
    let api: TraceLibrary
    /// The bench keeps none: its states have no end.
    let recording: URL?
    let telemetry: URL?
    let snapshots: Snapshots
    /// What the run is, as it says before its start.
    let info: SessionReply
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
    lastRequest = (request, library, recordings)
    recordsPower = request.recordPower
    if isBenchRun {
      benchBusy = true
      benchHouse = true
    } else {
      awake.hold(true)
    }
    let link = SessionLink()
    self.link = link
    let asked = speed
    var first = [SessionCommand]()
    if !isBenchRun {
      if traceMCU { first.append(.trace(true)) } else { traceGaps.stop(at: 0) }
    }
    if boardRun {
      if hasLinux { first.append(.robotMap(Self.robotMapPeriod)) }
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
        if !bench {
          files = try request.record.map { try RunRecording(at: $0) }
            ?? RunRecording(in: try recordings ?? Recordings.directory())
        }
        let snapshots = Snapshots(runtime: runtime, brushes: samples)
        // The bench takes its speed with its configuration; a run of a whole
        // robot says first whether it takes one.
        let session = try EngineSession(runtime, configuration: request.configuration(pace: bench ? asked : 1, record: files))
        files?.close()
        link.session = session
        let info = try session.command(.info)
        let opened = Opened(
          session: session, api: trace, recording: files?.events, telemetry: files?.telemetry,
          snapshots: snapshots, info: info)
        DispatchQueue.main.async {
          MainActor.assumeIsolated { self?.opened(opened, link: link, library: library) }
        }
        if info.pace && !bench && asked != 1 { try session.command(.pace(asked)) }
        link.starting = session
        for command in first { try session.command(command) }
        link.starting = nil
      } catch {
        link.starting = nil
        let message = error.localizedDescription
        // A run that did not start leaves no recording: the stop closes its
        // files first.
        _ = try? link.session?.command(.stop)
        link.session = nil
        files?.discard()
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
    rawOutputURL = nil
    robotLive.attach(nil)
    phase = L.phaseError
    failure = message
    linuxConsole.append([message])
    resetting = false
  }

  private func opened(_ opened: Opened, link: SessionLink, library: URL) {
    guard self.link === link else { return }
    physics.attach(library: library)
    snapshots = opened.snapshots
    opened.snapshots.wantsCloud = wantsCloud
    rawOutputURL = opened.recording
    telemetryURL = opened.telemetry
    recording = RobotRun.emptyRecording(opened.api)
    if !isBenchRun {
      robotLive.attach(opened.snapshots)
      brushes.attach(physics.shared)
    }
    commands = opened.info.commands
    controls = RunControls(pace: opened.info.pace, step: opened.info.step)
    mcuChannel = opened.info.mcuConsole
    read(opened.session, opened.snapshots, link: link)
  }

  /// The run's rows, read on a thread of their own and taken from there.
  private func read(_ session: EngineSession, _ snapshots: Snapshots, link: SessionLink) {
    let control = control, run = runs
    var reader = RunReader(session: session, snapshots: snapshots, translation: RunTranslation(run: runs, byteTerminal: isBenchRun, mcuConsole: mcuChannel))
    let thread = Thread { [weak self] in
      reader.read {
        // Once nothing more comes, ask how the run did.
        control.sync { Result { try session.command(.stop) } }
      } show: { [weak self] update in
        guard let self, self.runs == run else { return }
        // A bench that was stopped is let go at once; its cloud still comes.
        if self.link === link { self.apply(update) } else if self.link == nil { self.take(cloudOf: update) }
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

  func finish(_ result: Result<SessionReply, Error>, readFailed: Bool) {
    if isBenchRun {
      if let problem = Self.problem(result) { failBench(problem) }
      return
    }
    let problem = Self.problem(result)
    if let problem {
      if failure == nil { failure = problem }
      linuxConsole.append([problem])
    }
    // A run that stopped and still has an error could not be recorded whole.
    var outputFailed = readFailed
    if case .success(let reply) = result, reply.error != nil, reply.state == "stopped" { outputFailed = true }
    drop(link)
    link = nil
    (lastRow, lastTruth) = (snapshots?.live, snapshots?.truth)
    snapshots = nil
    robotLive.attach(nil)
    awake.hold(false)
    paused = false
    running = false
    phase = outputFailed ? L.phaseOutputError
      : (problem != nil ? L.phaseError : (stopping ? L.phaseStopped : L.phaseFinished))
    stepping = false
    if resetting, let last = lastRequest {
      resetting = false
      relaunch(last)
    }
  }

  func stop() {
    if isBenchRun {
      endBench(L.phaseStopped)
      return
    }
    guard commandable else { return }
    resetting = false
    link?.stopBeside()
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
}
