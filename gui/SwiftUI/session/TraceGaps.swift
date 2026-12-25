// SPDX-License-Identifier: Apache-2.0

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
