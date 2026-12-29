// SPDX-License-Identifier: Apache-2.0
import Combine
import Foundation

/// One physics step in the layout the view library takes, sampled at its
/// beginning. All left/right pairs follow the model's +Y / −Y convention.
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

/// Observable display cursor into the Rust view, which owns retention, reset,
/// range and drop rules.
@MainActor final class PhysicsHistory: ObservableObject {
  static let capacity = 48_000
  @Published private(set) var revision = 0
  /// Samples the run told that never reached the history.
  private var missed: UInt64 = 0
  /// Rows of the run other than samples that were lost, told beside them.
  private(set) var eventsLost: UInt64 = 0
  private(set) var shared: NativeView?
  var count: Int { Int(shared?.summary.count ?? 0) }
  var dropped: UInt64 { (shared?.summary.dropped ?? 0) + missed }
  var oldest: PhysicsV1? { shared?.oldest }
  var latest: PhysicsV1? { shared?.latest }

  func attach(library: URL, packaged: URL? = ViewRuntime.bundled) {
    shared = NativeView(library: library, packaged: packaged)
  }

  func clear() {
    shared?.clear()
    missed = 0
    eventsLost = 0
    revision += 1
  }

  func append(_ samples: [PhysicsV1], lost: Int, eventsLost events: Int = 0) {
    if events > 0 {
      eventsLost += UInt64(events)
      revision += 1
    }
    guard let shared, !samples.isEmpty || lost > 0 else { return }
    // The view takes at most its own capacity at once.
    for start in stride(from: 0, to: samples.count, by: Self.capacity) {
      let batch = Array(samples[start..<min(start + Self.capacity, samples.count)])
      guard shared.append(batch, count: batch.count, dropped: 0) else { return }
    }
    missed += UInt64(lost)
    revision += 1
  }

  /// The newest sample at or before the MCU tick.
  func sample(at tick: UInt64) -> PhysicsV1? { shared?.row(at: tick) }

  func samples(from start: UInt64, through end: UInt64) -> [PhysicsV1] {
    shared?.samples(from: start, through: end) ?? []
  }
}
