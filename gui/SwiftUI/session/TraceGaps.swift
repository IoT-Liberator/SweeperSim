// SPDX-License-Identifier: Apache-2.0

/// The spans of a run that hold none of the MCU's transfers, on the MCU clock:
/// not recorded, or lost. A view draws them as unknown, never as silence.
struct TraceGaps: Equatable, Sendable {
  struct Gap: Equatable, Sendable {
    /// Recording stopped here.
    var from: UInt64
    /// And started again here; nil while it is still off.
    var to: UInt64?
  }
  var gaps = [Gap]()
  var isEmpty: Bool { gaps.isEmpty }

  /// Whether anything between `older` and `newer` went unrecorded.
  func interrupts(_ older: UInt64, _ newer: UInt64) -> Bool {
    gaps.contains { $0.from < newer && ($0.to.map { $0 > older } ?? true) }
  }
  /// The spans that began at or after `older` and before `newer`, newest first.
  func begun(from older: UInt64, before newer: UInt64) -> [Gap] {
    gaps.filter { $0.from >= older && $0.from < newer }.reversed()
  }

  /// The views that draw MCU transfers, and whether one is on screen: the MCU
  /// Focus screen, or the Simulation screen's analyzer.
  static func wanted(focusScreen: Bool, simulationScreen: Bool, analyzerShown: Bool) -> Bool {
    focusScreen || (simulationScreen && analyzerShown)
  }
}
