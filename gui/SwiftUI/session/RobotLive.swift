// SPDX-License-Identifier: Apache-2.0
import Combine
import Foundation

/// Rows are compared by their bytes: the engine writes the reserved ones as 0.
extension sweepersim_live_v1: Equatable {
  public static func == (a: Self, b: Self) -> Bool {
    withUnsafeBytes(of: a) { a in withUnsafeBytes(of: b) { a.elementsEqual($0) } }
  }
}

/// The time of the bumper's mark, apart from the samples: what shows it is
/// built again only while the bumper is or was pressed.
@MainActor final class BumpMark: ObservableObject {
  @Published private(set) var time: Double?

  /// Seconds of the run while the sample has the bumper pressed.
  nonisolated static func seconds(_ row: sweepersim_live_v1?) -> Double? {
    guard let row, row.bumper != 0 else { return nil }
    return Double(mcuTicks(ns: row.ns)) / 72e6
  }

  func take(_ row: sweepersim_live_v1?) {
    let next = Self.seconds(row)
    if next != time { time = next }
  }
}

/// Only the views that show these numbers subscribe; the numbers change ten times a second at
/// most, so sampling does not wake the whole window.
@MainActor final class RobotLive: ObservableObject {
  @Published private(set) var latest: sweepersim_live_v1?
  private var timer: AnyCancellable?
  private var newest: (() -> sweepersim_live_v1?)?
  let bump = BumpMark()

  /// `newest` reads the run's newest row; nil while there is no run to follow.
  func attach(_ newest: (() -> sweepersim_live_v1?)?) {
    timer = nil
    self.newest = newest
    latest = nil
    bump.take(nil)
    guard newest != nil else { return }
    timer = Timer.publish(every: 1.0 / 10, on: .main, in: .common)
      .autoconnect().sink { [weak self] _ in self?.sample() }
  }

  func sample() {
    let next = newest?()
    if next != latest { latest = next }
    bump.take(next)
  }
}
