// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The MCU alone: run, step, drive and place it.
extension RobotRun {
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
    send(.pace(speed))
    send(goal.map { .runUntil($0) } ?? .resume)
  }

  /// A bench pauses by itself where it was to run until. The mark may be of
  /// an earlier pause, so the engine is asked how it stands now.
  func benchPaused() {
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

  func pauseBench() {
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
  func receive(bench state: BenchState) {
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

  func failBench(_ message: String) {
    failure = message
    endBench(L.phaseError)
  }

  func endBench(_ final: String) {
    link?.stopBeside()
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
}
