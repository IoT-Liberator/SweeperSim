// SPDX-License-Identifier: Apache-2.0
import AppKit

/// An action that happens once, whoever asks first.
@MainActor private final class Once {
  private var action: (@MainActor () -> Void)?
  init(_ action: @escaping @MainActor () -> Void) { self.action = action }
  func call() {
    action?()
    action = nil
  }
}

/// The life of a run: the handle it is told through, its start, its end and a
/// reset.
extension RobotRun {
  func openHandle() {
    let places: AppPlaces
    do { places = try AppPlaces.current() } catch { return openFailed(error.localizedDescription) }
    Task { [weak self] in
      do {
        let handle = try await AppHandle.open(places)
        self?.opened(handle)
      } catch { self?.openFailed(error.localizedDescription) }
    }
  }

  private func opened(_ handle: AppHandle) {
    self.handle = handle
    watch = handle.watch()
    var asked: [Any] = [wants]
    if let index = SharedData.speeds.firstIndex(of: speed) { asked.append(["speed": index]) }
    asked += queued
    queued = []
    // All of it before the first poll, which takes a start that is not told
    // yet for one that failed.
    for action in asked { act(action, on: handle) }
    poll(now: true)
  }

  private func openFailed(_ why: String) {
    openFailure = why
    queued = []
    if launching { fail(why) }
  }

  /// Tell the session `action`, and take what it has done at once. A refusal
  /// of the action is shown; what the run refuses comes with a later poll.
  func tell(_ action: Any) {
    guard let handle else {
      if openFailure == nil { queued.append(action) }
      return
    }
    act(action, on: handle)
    poll(now: true)
  }

  private func act(_ action: Any, on handle: AppHandle) {
    do { try handle.act(action) } catch {
      failure = error.localizedDescription
      linuxConsole.note(error.localizedDescription)
    }
  }

  private var wants: [String: Any] {
    ["wants": ["transfers": viewNeedsTrace, "cloud": wantsCloud, "power": wantsPower]]
  }

  func tellWants() { tell(wants) }

  var canReset: Bool { lastRequest != nil }

  /// The selected run: the scene chosen in the app (see `SceneLibrary`), the
  /// robot and its processors.
  private func request() throws -> SessionRequest {
    guard let scene = SceneLibrary.shared.current else { throw AppRefusal(L.errorNoScene) }
    return try setup.request(scene: scene, bundled: bundled)
  }

  func start() {
    guard !running else { return }
    do {
      launch(try request())
      // A recording file is one run's: the next one records where runs do.
      setup.record = nil
    } catch {
      clear()
      fail(error.localizedDescription)
      linuxConsole.note(error.localizedDescription)
    }
  }

  /// Start one run. `start()` supplies the chosen one; checks supply their own.
  /// Returns at once: the session opens off the main thread.
  func launch(_ request: SessionRequest) {
    guard !running else { return }
    clear()
    if let openFailure { return fail(openFailure) }
    readRobot()
    lastRequest = request
    begin(bench: request.kind == .bench, records: request.recordPower)
    tell(["start": request.json])
  }

  /// A start has been asked: until its run is there, it loads.
  private func begin(bench: Bool, records: Bool) {
    isBenchRun = bench
    recordsPower = records
    launching = true
    resetting = false
    stopping = false
    running = true
    paused = bench
    phase = L.phaseLoading
    benchBusy = bench
    benchHouse = true
    awake.hold(true)
  }

  /// A run that could not be started.
  func fail(_ why: String) {
    ended()
    phase = L.phaseError
    failure = why
  }

  /// Nothing goes on any more.
  func ended() {
    launching = false
    resetting = false
    running = false
    paused = false
    stopping = false
    stepping = false
    benchBusy = false
    benchUntil = nil
    isBenchRun = false
    effectiveSpeed = nil
    truePlace = nil
    softReader = nil
    robotLive.attach(nil)
    awake.hold(false)
  }

  /// Cold start: the same request, from reset. A recording of the user's own is
  /// not written again, so the next run records where runs are recorded.
  func reset() {
    guard let request = lastRequest, !launching else { return }
    if running {
      // The run is shown until the next one starts to load.
      resetting = true
    } else {
      clear()
      readRobot()
      lastRequest = request
      begin(bench: request.kind == .bench, records: request.recordPower)
    }
    tell("again")
  }

  /// The run that is shown ends for the one that now loads.
  func startOver() {
    let request = lastRequest
    clear()
    readRobot()
    lastRequest = request
    begin(bench: request?.kind == .bench, records: request?.recordPower == true)
  }

  func stop() {
    guard running, !stopping else { return }
    resetting = false
    stopping = true
    phase = L.phaseStopping
    tell("stop")
  }

  /// Stop the run for good, and call `closed` once the session has closed its
  /// files, or after `limit` seconds. It comes on the main thread, also while
  /// AppKit waits there for the answer to a quit; nothing waits for it.
  func shutDown(within limit: TimeInterval, _ closed: @escaping @MainActor () -> Void) {
    let once = Once(closed)
    // Never from within this call.
    let answer: @MainActor () -> Void = {
      CFRunLoopPerformBlock(CFRunLoopGetMain(), CFRunLoopMode.commonModes.rawValue) {
        MainActor.assumeIsolated { once.call() }
      }
      CFRunLoopWakeUp(CFRunLoopGetMain())
    }
    let timer = Timer(timeInterval: limit, repeats: false) { _ in MainActor.assumeIsolated { once.call() } }
    RunLoop.main.add(timer, forMode: .common)
    resetting = false
    queued = []
    guard handle != nil else { return answer() }
    whenClosed = answer
    tell("close")
  }
}
