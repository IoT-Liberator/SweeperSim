// SPDX-License-Identifier: Apache-2.0
import Combine
import Foundation

/// One physics step in the layout of view.h, sampled at its beginning. All left/right pairs follow the model's +Y / −Y convention.
struct PhysicsV1: Sendable, Equatable {
  static let size: UInt32 = 232
  static let stepTicks: UInt64 = 180_000

  var abi: UInt32 = 0, size = PhysicsV1.size, run: UInt32 = 0, epoch: UInt32 = 0
  var sequence: UInt64 = 0, ticks: UInt64 = 0
  var roll = 0.0, pitch = 0.0  // radians
  /// Specific force at the axle reference, body +X forward, +Y left,
  /// +Z up (+g at rest), m/s². Angular velocity around body +Z in rad/s.
  var accelX = 0.0, accelY = 0.0, accelZ = 0.0, yawRate = 0.0
  /// Travel from the SDF pose (+ into the body), then spring compression
  /// from the spring's unloaded position, both in metres.
  var suspensionL = 0.0, suspensionR = 0.0, compressionL = 0.0, compressionR = 0.0
  var angleL = 0.0, angleR = 0.0, speedL = 0.0, speedR = 0.0  // rad, rad/s
  var rimL = 0.0, rimR = 0.0, loadL = 0.0, loadR = 0.0  // m/s, N
  var swivel = 0.0, roller = 0.0  // rad about the fork's +Z, then local +Y
  var bumper = 0.0, cap = 0.0  // m, negative when pressed
  var head = 0.0, rpm = 0.0  // beam angle from +X, counterclockwise, and rpm
  var flags: UInt32 = 0, model: UInt32 = 0
  var hasHead: Bool { flags & 1 != 0 }
  var spinning: Bool { flags & 2 != 0 }
  var slipL: Bool { flags & 4 != 0 }
  var slipR: Bool { flags & 8 != 0 }
  var hasCap: Bool { flags & 16 != 0 }
  var hasRoller: Bool { flags & 32 != 0 }
  var mainBrush: Bool { flags & 128 != 0 }
  var sideBrush: Bool { flags & 256 != 0 }
}

/// The physics steps the run's view holds, which owns retention, reset, range
/// and drop rules.
@MainActor final class PhysicsHistory: ObservableObject {
  static let capacity = 48_000
  @Published private(set) var revision = 0
  /// Samples the run told that never reached the history.
  private var missed: UInt64 = 0
  /// Rows of the run other than samples that were lost, told beside them.
  private(set) var eventsLost: UInt64 = 0
  private(set) var shared: PhysicsView?
  var count: Int { Int(shared?.summary.count ?? 0) }
  var dropped: UInt64 { (shared?.summary.dropped ?? 0) + missed }
  var oldest: PhysicsV1? { shared?.oldest }
  var latest: PhysicsV1? { shared?.latest }

  /// The view of the run that is now shown.
  func show(_ view: PhysicsView?) {
    clear()
    shared = view
  }

  func clear() {
    shared = nil
    missed = 0
    eventsLost = 0
    revision += 1
  }

  /// Take what the view holds now, and what the run says was lost.
  func update(lost: UInt64, eventsLost events: UInt64) {
    let changed = shared?.refresh() == true
    guard changed || lost != missed || events != eventsLost else { return }
    (missed, eventsLost) = (lost, events)
    revision += 1
  }

  /// The view's newest sample now, for what draws between two polls.
  func newest() -> PhysicsV1? { shared?.row(at: .max) }

  /// The newest sample at or before the MCU tick.
  func sample(at tick: UInt64) -> PhysicsV1? { shared?.row(at: tick) }

  func samples(from start: UInt64, through end: UInt64) -> [PhysicsV1] {
    shared?.samples(from: start, through: end) ?? []
  }
}
