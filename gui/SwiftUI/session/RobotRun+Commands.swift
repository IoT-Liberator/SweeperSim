// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the window tells a run, and how it reaches the engine.
extension RobotRun {
  func isFitted(_ part: RemovablePart) -> Bool { changedParts[part.id] ?? part.fitted }
  /// The run goes on and its processors are told of the part.
  func canFit(_ part: RemovablePart) -> Bool { running && commandable && (part.libraries || hasLinux) }

  /// Put the part on the robot or take it off, as a hand would.
  func fit(_ part: RemovablePart, _ fitted: Bool) {
    guard canFit(part) else { return }
    send(.part(part.id, fitted))
    changedParts[part.id] = fitted
  }

  /// One step of a run of a whole robot, which it pauses first.
  func stepRun() {
    guard !isBenchRun, commandable, controls?.step == true, !stepping else { return }
    if !paused { togglePause() }
    stepping = true
    send(
      .step(ns: SharedData.runStepNS), reply: { [self] _ in stepping = false },
      refused: { [self] why in
        stepping = false
        failure = why
      })
  }

  /// Whether the run takes commands.
  var commandable: Bool { link != nil && !stopping }

  /// Tell the engine `command`, after what it was told before. `reply` and
  /// `refused` come back on the main thread while the run is still this one;
  /// without `refused` a refusal is shown.
  func send(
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
              self.linuxConsole.append([error.localizedDescription])
            }
          }
        }
      }
    }
  }

  /// Let the session go, where waiting for its end does no harm.
  func drop(_ link: SessionLink?) {
    guard let link else { return }
    control.async { link.session = nil }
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

  func sendRobotKey(_ key: String) {
    guard commandable, !isBenchRun, let button = panelKeys.first(where: { $0.key == key })?.id else { return }
    send(.button(button))
  }

  /// Give the robot one of `commands`, as its phone app would.
  func sendCommand(_ id: String) {
    guard commandable else { return }
    send(.command(id))
  }

  func sendUART0(_ text: String) {
    guard commandable, boardRun else { return }
    send(.console(Data((text + "\n").utf8)))
  }
}
