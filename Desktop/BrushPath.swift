// SPDX-License-Identifier: Apache-2.0
import Foundation
import simd

/// Only requests can be observed. A board acknowledgement is for the GPIO
/// press. It carries no brush enable bits, duty, speed or cleaning mode.
enum BrushRequest: UInt32 {
  case startOrStop = 1, dock, spot, scheduledStart

  init?(key: String) {
    switch key {
    case "A": self = .startOrStop
    case "B": self = .dock
    case "C": self = .spot
    default: return nil
    }
  }
}

/// One short queue per run. The render loop adds only the snapshot that
/// placed the chassis. The UI collector takes the queue every 50 ms, adding
/// its own last sample even if the scene was hidden. No engine lock.
final class BrushSamples: @unchecked Sendable {
  private let lock = NSLock()
  private var frames = [TruthV1]()
  private var overflow = false

  func record(_ sample: TruthV1) {
    lock.lock()
    defer { lock.unlock() }
    if let last = frames.last, last.run == sample.run, sample.sequence <= last.sequence { return }
    if frames.count == 256 {
      frames.removeAll(keepingCapacity: true)
      overflow = true
    }
    frames.append(sample)
  }

  func take(through last: PhysicsV1? = nil) -> (frames: [TruthV1], gap: Bool) {
    lock.lock()
    defer { lock.unlock() }
    defer { overflow = false }
    // Truth is published just before physics. A frame delivered during
    // the drain may already belong to the next batch.
    if let last, let i = frames.firstIndex(where: {
      $0.run == last.run && $0.epoch == last.epoch && $0.ticks > last.ticks
    }) {
      let ready = Array(frames[..<i])
      frames.removeFirst(i)
      return (ready, overflow)
    }
    defer { frames = [] }
    return (frames, overflow)
  }
}

/// The two inputs are independent even though the present engine only
/// provides a common proxy. A stopped motor never joins two active spans.
struct BrushDrive: Equatable {
  var main: Bool
  var side: Bool
  static let off = BrushDrive(main: false, side: false)

  /// A preview has no elapsed time on its first frame or immediately on
  /// resuming. Keep the display link alive until the next simulated turn.
  func needsFrames(changed: Bool) -> Bool { changed || self != .off }
}
