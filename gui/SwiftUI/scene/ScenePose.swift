// SPDX-License-Identifier: Apache-2.0
import Foundation
import simd

/// The newest physics step of the run, handed from the main thread to the
/// render thread, with how long each brush motor had been driven by then.
final class RigFeed: @unchecked Sendable {
  struct Sample: Sendable {
    var frame: PhysicsV1
    /// Main and side.
    var seconds: SIMD2<Double>
    /// 1 for a motor that is driven in this step, else 0.
    var on: SIMD2<Double>
  }

  private let lock = NSLock()
  private var held: Sample?

  var sample: Sample? {
    lock.lock()
    defer { lock.unlock() }
    return held
  }

  func set(_ new: Sample?) {
    lock.lock()
    held = new
    lock.unlock()
  }
}

/// Poses the joints of the robot in the scene, once per rendered frame, from
/// the physics step the window was last handed. That comes some 20 times a
/// second, so the turning joints are carried on to the tick of the true state.
/// The chassis' place and tilt are the frame driver's.
final class ScenePose: @unchecked Sendable {
  /// The furthest a sample is carried on, simulated seconds.
  static let ahead = 0.5
  /// The most a brush turns from one frame to the next, radians: more, and
  /// its arms look as if they stood still or ran backwards.
  static let step = 24 * Double.pi / 180
  /// Joints that have not moved for this long are still.
  static let quiet = 0.15

  private let rig: RigPresentation
  /// Brush running time as the sample has it and as it is drawn.
  private var run: UInt32?
  private var target = SIMD2<Double>.zero, drawn = SIMD2<Double>.zero
  private var moved = -Double.infinity
  private let lock = NSLock()
  private var drawnTick: UInt64 = 0

  init(_ rig: RigPresentation) { self.rig = rig }

  /// Whether the run has gone on since the last frame with a joint turning.
  func turning(_ truth: BrushTruth?, feed: RigFeed?) -> Bool {
    guard let truth, let sample = feed?.sample, truth.run == sample.frame.run else { return false }
    let frame = sample.frame
    guard sample.on != .zero || frame.spinning || frame.speedL != 0 || frame.speedR != 0 else { return false }
    lock.lock()
    defer { lock.unlock() }
    return truth.ticks > drawnTick
  }

  /// The render thread's. True while the joints move.
  func draw(_ feed: RigFeed?, truth: BrushTruth?, live: Bool, at now: Double) -> Bool {
    let sample = feed?.sample
    var frame = sample?.frame
    var ahead = 0.0
    if let truth, let read = frame, truth.run == read.run {
      ahead = min(Self.ahead, max(0, (Double(truth.ticks) - Double(read.ticks)) / 72_000_000))
      frame!.angleL += read.speedL * ahead
      frame!.angleR += read.speedR * ahead
      if truth.hasHead { frame!.head = truth.head }
      lock.lock()
      drawnTick = truth.ticks
      lock.unlock()
    }
    frame?.roll = 0
    frame?.pitch = 0
    advance(sample, ahead)
    if rig.draw(sample: frame, running: live && frame != nil, time: (drawn.x, drawn.y)) { moved = now }
    return now - moved < Self.quiet
  }

  private func advance(_ sample: RigFeed.Sample?, _ ahead: Double) {
    guard let sample, sample.frame.run == run else {
      run = sample?.frame.run
      target = sample?.seconds ?? .zero
      drawn = target
      return
    }
    let next = sample.seconds + sample.on * ahead
    let limit = SIMD2(rig.mainRPM, rig.sideRPM).map { $0 > 0 ? Self.step / ($0 * .pi / 30) : 0 }
    drawn += simd_clamp(next - target, .zero, limit)
    target = simd_max(target, next)
  }
}

private extension SIMD2<Double> {
  func map(_ f: (Double) -> Double) -> SIMD2<Double> { SIMD2(f(x), f(y)) }
}
