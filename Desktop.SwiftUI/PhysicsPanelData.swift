// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Live views follow their own source. A pinned cursor remains valid on
/// both timelines, even if a silent bus has no transfer at the latest step.
func analyzerLastTick(
  transfer: UInt64?, physics: UInt64?, cursor: UInt64?, followingPhysics: Bool
) -> UInt64 {
  if cursor != nil { return max(transfer ?? 0, physics ?? 0) }
  return followingPhysics ? physics ?? transfer ?? 0 : transfer ?? 0
}

/// A physics lane is entirely a projection of one engine sample. Keep the
/// drive's sign and the castor's whole turns. Inward bumper travel is positive.
enum PhysicsLane: CaseIterable {
  case roll, pitch, accelX, accelY, accelZ, yawRate
  case springL, springR, wheelL, wheelR, rimL, rimR, loadL, loadR, slipL, slipR
  case castor, bumper

  func value(_ sample: PhysicsV1) -> Double {
    switch self {
    case .roll: sample.roll * 180 / .pi
    case .pitch: sample.pitch * 180 / .pi
    case .accelX: sample.accelX
    case .accelY: sample.accelY
    case .accelZ: sample.accelZ
    case .yawRate: sample.yawRate * 180 / .pi
    case .springL: sample.compressionL * 1000
    case .springR: sample.compressionR * 1000
    case .wheelL: sample.speedL * 30 / .pi
    case .wheelR: sample.speedR * 30 / .pi
    case .rimL: sample.rimL
    case .rimR: sample.rimR
    case .loadL: sample.loadL
    case .loadR: sample.loadR
    case .slipL: sample.slipL ? 1 : 0
    case .slipR: sample.slipR ? 1 : 0
    case .castor: sample.swivel * 180 / .pi
    case .bumper: -sample.bumper * 1000
    }
  }

  /// Opposite sides share the same vertical scale so amplitudes can be
  /// compared directly. Scale changes in powers of two to avoid jitter.
  var scaleGroup: PhysicsLane {
    switch self {
    case .springR: .springL
    case .wheelR: .wheelL
    case .rimR: .rimL
    case .loadR: .loadL
    case .slipR: .slipL
    default: self
    }
  }

  var digital: Bool { self == .slipL || self == .slipR }
}

/// A step holds until the next 2.5 ms boundary, even in a 1 ms window.
/// Never borrow a future sample, extend through a gap or join two epochs.
struct PhysicsWindow {
  let start, end, span: UInt64

  init(end: UInt64, span: UInt64) {
    self.end = end
    self.span = span
    start = end > span ? end - span : 0
  }

  var firstTick: UInt64 {
    start >= PhysicsV1.stepTicks ? start - PhysicsV1.stepTicks + 1 : 0
  }

  func current(_ samples: [PhysicsV1]) -> PhysicsV1? {
    guard let last = samples.last, last.ticks <= end, end - last.ticks < PhysicsV1.stepTicks
    else { return nil }
    return last
  }

  static func adjacent(_ a: PhysicsV1, _ b: PhysicsV1) -> Bool {
    a.run == b.run && a.epoch == b.epoch && b.sequence == a.sequence + 1
      && b.ticks == a.ticks + PhysicsV1.stepTicks
  }

  static func scales(_ samples: [PhysicsV1]) -> [PhysicsLane: Double] {
    var peaks = [PhysicsLane: Double]()
    for lane in PhysicsLane.allCases {
      let group = lane.scaleGroup
      let peak = samples.reduce(peaks[group] ?? 0.001) { max($0, abs(lane.value($1))) }
      peaks[group] = lane.digital ? 1 : exp2(ceil(log2(peak)))
    }
    return peaks
  }
}
