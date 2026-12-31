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
  func opened() {
    watch = handle.watch()
    act(wants)
    if let index = SharedData.speeds.firstIndex(of: speed) { act(["speed": index]) }
    poll(now: true)
  }

  /// Tell the session `action`, and take what it has done at once. A refusal
  /// of the action is shown; what the run refuses comes with a later poll.
  func tell(_ action: Any) {
    act(action)
    poll(now: true)
  }

  private func act(_ action: Any) {
    do { try handle.act(action) } catch {
      failure = error.localizedDescription
      linuxConsole.note(error.localizedDescription)
    }
  }

  private var wants: [String: Any] {
    ["wants": ["transfers": viewNeedsTrace, "cloud": wantsCloud, "power": wantsPower]]
  }

  func tellWants() { tell(wants) }

  var canReset: Bool { lastStart != nil }

  /// Run the choices applied, in the scene chosen in the app (see
  /// `SceneLibrary`).
  func start(in other: URL? = nil) {
    guard !running else { return }
    guard let scene = other ?? SceneLibrary.shared.current else { return refuse(L.errorNoScene) }
    let next = nextChoice
    begin(["run": scene.path], bench: next.bench, records: next.power)
  }

  /// Start one run of settings of the caller's own, as the checks do
  /// (`app.h`: "start").
  func launch(_ settings: [String: Any], bench: Bool = false) {
    begin(["start": settings], bench: bench, records: settings["power"] as? Bool == true)
  }

  /// Returns at once: the session opens off the main thread. The run that is
  /// shown stays until the new one is there.
  private func begin(_ action: Any, bench: Bool, records: Bool) {
    guard !running else { return }
    do { try handle.act(action) } catch { return refuse(error.localizedDescription) }
    failure = nil
    if shownRun == 0 {
      clear()
      adoptChoice()
      readRobot()
    }
    lastStart = (bench, records)
    loading(bench: bench, records: records)
    poll(now: true)
  }

  /// A start that was refused at once.
  private func refuse(_ why: String) {
    if shownRun == 0 { clear() }
    fail(why)
    linuxConsole.note(why)
  }

  /// A start has been asked: until its run is there, it loads.
  func loading(bench: Bool, records: Bool) {
    isBenchRun = bench
    if shownRun == 0 { recordsPower = records }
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
    guard let last = lastStart, !launching else { return }
    if running {
      resetting = true
    } else {
      failure = nil
      loading(bench: last.bench, records: last.records)
    }
    tell("again")
  }

  /// The run that is shown makes way for the one that is now there.
  func startOver() {
    let last = lastStart
    clear()
    adoptChoice()
    readRobot()
    lastStart = last
    loading(bench: last?.bench == true, records: last?.records == true)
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
    whenClosed = answer
    tell("close")
  }
}
