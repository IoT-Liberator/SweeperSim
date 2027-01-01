// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the window tells a run.
extension RobotRun {
  func isFitted(_ part: RemovablePart) -> Bool { changedParts[part.id] ?? part.fitted }
  /// The run goes on and its processors are told of the part.
  func canFit(_ part: RemovablePart) -> Bool { running && commandable && (part.libraries || hasLinux) }

  /// Put the part on the robot or take it off, as a hand would.
  func fit(_ part: RemovablePart, _ fitted: Bool) {
    guard canFit(part) else { return }
    changedParts[part.id] = fitted
    tell(["fit": [part.id, fitted] as [Any]])
  }

  /// One step of a run of a whole robot, which it pauses first.
  func stepRun() {
    guard !isBenchRun, commandable, controls?.step == true, !stepping else { return }
    stepping = true
    tell(["step": 0])
  }

  /// Whether the run takes commands.
  var commandable: Bool { running && !launching && !stopping }

  func togglePause() {
    if isBenchRun {
      if paused { runBench() } else { pauseBench() }
      return
    }
    // Also while the run starts: the app keeps the pause for it.
    guard running, !stopping else { return }
    tell("play")
  }

  func sendRobotKey(_ key: String) {
    guard commandable, !isBenchRun, let button = panelKeys.first(where: { $0.key == key })?.id else { return }
    tell(["key": button])
  }

  /// Give the robot one of `commands`, as its phone app would.
  func sendCommand(_ id: String) {
    guard commandable else { return }
    tell(["command": id])
  }

  func sendUART0(_ text: String) {
    // Only the emulated board has a serial console to type into.
    guard commandable, last.flags & SWEEPERSIM_APP_BOARD != 0 else { return }
    tell(["type": text])
  }
}
