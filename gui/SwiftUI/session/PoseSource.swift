// SPDX-License-Identifier: Apache-2.0
import Foundation
import QuartzCore
import simd

/// The simulation's true state as the engine publishes it (`SweeperSimTruthV1` in
/// `crates/sim-core/src/observe/true_pose.rs`): one snapshot per 2.5 ms of virtual time,
/// readable from any thread. The layout is the C struct's; `MemoryLayout`
/// is checked against its 144 bytes in the session checks.
struct TruthV1 {
  var abi: UInt32 = 0
  /// Set by the caller to `TruthV1.size` before the call.
  var size: UInt32 = TruthV1.size
  var run: UInt32 = 0
  var epoch: UInt32 = 0
  var sequence: UInt64 = 0
  /// Virtual time, 72 MHz board ticks.
  var ticks: UInt64 = 0
  /// Axle midpoint and heading in scene metres and radians (not wrapped).
  var x = 0.0, y = 0.0, yaw = 0.0
  /// Height of the axle point, roll and pitch.
  var z = 0.0, roll = 0.0, pitch = 0.0
  /// The scanner turntable's axis in scene metres.
  var scannerX = 0.0, scannerY = 0.0
  /// The turntable's beam relative to the robot's heading, radians
  /// counterclockwise, and its speed in rpm.
  var head = 0.0, rpm = 0.0
  /// The head's place among the scanner's samples, 0 up to `bins`.
  var bin = 0.0
  /// The scanner's optical plane at its axis, and the floor the robot
  /// started on, in the mesh's own vertical frame (`z` counts from the floor).
  var scannerZ = 0.0, floorZ = 0.0
  var flags: UInt32 = 0
  var bins: UInt32 = 0

  static let size: UInt32 = 144
  var hasHead: Bool { flags & 1 != 0 }
  var spinning: Bool { flags & 2 != 0 }
}

/// Reads the engine's snapshot through the runtime library a run uses. It
/// keeps that runtime alive, so the library stays loaded while a render
/// thread may still call into it.
final class TruthReader: @unchecked Sendable {
  typealias Call = @convention(c) (UnsafeMutableRawPointer?) -> Int32
  private let keepAlive: AnyObject
  private let call: Call

  init(keepAlive: AnyObject, call: Call) {
    self.keepAlive = keepAlive
    self.call = call
  }

  /// The latest snapshot; nil before the run has published one, or when the
  /// call lost a race with the writer (the next call is the answer).
  func read() -> TruthV1? {
    var snapshot = TruthV1()
    let status = withUnsafeMutablePointer(to: &snapshot) { call(UnsafeMutableRawPointer($0)) }
    return status == 0 && snapshot.abi == 1 && snapshot.sequence > 0 ? snapshot : nil
  }
}

/// Snapshot interpolation of a pose that arrives in steps, for a run whose
/// engine has no true-state snapshot: the pose is shown one sample behind,
/// moving from the previous sample to the latest over the interval that
/// separated their arrivals, and held at the latest when none comes. A
/// sample far from the last one, or the start of a scene, snaps. Pure: the
/// caller passes the clock.
struct PoseGlide {
  struct Sample: Equatable {
    var stamp: Double
    var pose: SIMD3<Double>
  }
  /// A sample further than this from the last one is a jump, not motion.
  static let jump = 1.0
  private static let kept = 8
  private(set) var samples = [Sample]()
  /// Seconds between samples as they arrive, smoothed.
  private(set) var interval = 0.2
  private var lastArrival: Double?

  mutating func reset() {
    samples = []
    lastArrival = nil
  }

  /// The pose `[x, y, yaw]` as it is now; the same pose again changes nothing.
  mutating func push(_ pose: SIMD3<Double>, at now: Double) {
    guard let last = samples.last else {
      samples = [Sample(stamp: now, pose: pose)]
      lastArrival = now
      return
    }
    if last.pose == pose { return }
    if hypot(pose.x - last.pose.x, pose.y - last.pose.y) > Self.jump {
      samples = [Sample(stamp: now, pose: pose)]
      lastArrival = now
      return
    }
    if let before = lastArrival, now - before <= 5 * interval {
      interval = min(5, max(0.02, 0.75 * interval + 0.25 * (now - before)))
    }
    lastArrival = now
    var stamp = last.stamp + interval
    if abs(stamp - now) > interval {
      // Off the rhythm: a pause, a stall or a change of pace. The glide gets
      // its normal length, from where the display holds now.
      stamp = now
      let floor = samples.count > 1 ? samples[samples.count - 2].stamp + 0.001 : -Double.infinity
      samples[samples.count - 1].stamp = max(floor, now - interval)
    } else {
      stamp = min(max(stamp, now - 0.5 * interval), now + 0.5 * interval)
      stamp = max(stamp, last.stamp + 0.001)
    }
    samples.append(Sample(stamp: stamp, pose: pose))
    if samples.count > Self.kept { samples.removeFirst(samples.count - Self.kept) }
  }

  /// The pose to show at `now`, and whether it is still on its way.
  func shown(at now: Double) -> (pose: SIMD3<Double>, moving: Bool)? {
    guard let first = samples.first, let last = samples.last else { return nil }
    let t = now - interval
    if t >= last.stamp { return (last.pose, false) }
    if t <= first.stamp { return (first.pose, samples.count > 1) }
    var k = 0
    while k + 2 < samples.count && samples[k + 1].stamp <= t { k += 1 }
    let a = samples[k], b = samples[k + 1]
    let w = (t - a.stamp) / (b.stamp - a.stamp)
    let turn = atan2(sin(b.pose.z - a.pose.z), cos(b.pose.z - a.pose.z))
    return (
      SIMD3(a.pose.x + w * (b.pose.x - a.pose.x), a.pose.y + w * (b.pose.y - a.pose.y), a.pose.z + w * turn),
      true
    )
  }
}

/// Where the scene view puts the robot, the camera that follows it and the
/// scanner's beam, frame by frame. Prefers the engine's own snapshot (true
/// state at 400 Hz of virtual time, no latency, no smoothing); a run without
/// one falls back to `PoseGlide` over the 5 Hz POSE samples. Safe to call
/// from the main thread and from SceneKit's render thread.
final class PoseSource: @unchecked Sendable {
  /// What to draw at one instant.
  struct Shown {
    var x, y, yaw, z, roll, pitch: Double
    /// Where the scanner's beams are cast, from the snapshot.
    var lensZ: Double?
    /// From the engine's snapshot, not from POSE samples.
    var live: Bool
    var head: Head?
    var truth: TruthV1?
  }
  struct Head {
    var x, y: Double
    /// Bearing relative to the heading, radians, and position among the samples.
    var bearing, bin: Double
    var bins: Int
    var rpm: Double
    var spinning: Bool
  }

  /// A scene that has stopped changing for this long is still.
  static let quiet = 0.15

  private let lock = NSLock()
  private var reader: TruthReader?
  private var glide = PoseGlide()
  private var scene = ""
  private var lastSequence: UInt64 = 0
  private var lastRun: (UInt32, UInt32)?
  private var lastPose = SIMD3<Double>.zero
  private var lastChange = -Double.infinity
  private var lastMove = -Double.infinity
  private var drawn: Shown?
  private var changes = 0
  /// Counts the new samples and the changes of run; SwiftUI keys on it.
  var revision: Int {
    lock.lock()
    defer { lock.unlock() }
    return changes
  }

  /// The reader of the run in progress; nil when none is.
  func attach(_ new: TruthReader?) {
    lock.lock()
    defer { lock.unlock() }
    if new !== reader {
      reader = new
      lastSequence = 0
      lastRun = nil
      changes += 1
    }
  }

  /// The state the last frame was drawn from, for what SwiftUI draws over
  /// the scene: it takes its offsets from this, not from a read of its own.
  var presented: Shown? {
    lock.lock()
    defer { lock.unlock() }
    return drawn
  }

  /// The render loop records what it drew.
  func record(_ shown: Shown?) {
    lock.lock()
    drawn = shown
    lock.unlock()
  }

  /// The latest POSE sample, or nil with no run. A new scene starts afresh.
  func push(_ pose: [Double]?, scene name: String, at now: Double = CACurrentMediaTime()) {
    lock.lock()
    defer { lock.unlock() }
    if name != scene {
      scene = name
      glide.reset()
    }
    guard let pose, pose.count >= 3 else {
      glide.reset()
      return
    }
    let before = glide.samples.last
    glide.push(SIMD3(pose[0], pose[1], pose[2]), at: now)
    if glide.samples.last != before { changes += 1 }
  }

  /// The pose to draw at `now`, or nil when there is nothing but the
  /// caller's own sample. `beam` says the scanner's beam is drawn, so that a
  /// turning head counts as motion.
  func shown(at now: Double = CACurrentMediaTime(), beam: Bool = false) -> Shown? {
    lock.lock()
    defer { lock.unlock() }
    if let reader, let t = reader.read() {
      if lastRun.map({ $0 != (t.run, t.epoch) }) ?? true {
        // Another run, or the world was reset: nothing carries over.
        lastRun = (t.run, t.epoch)
        lastSequence = 0
        lastPose = SIMD3(t.x, t.y, t.yaw)
        lastMove = now
      }
      if t.sequence != lastSequence {
        lastSequence = t.sequence
        lastChange = now
      }
      let at = SIMD3(t.x, t.y, t.yaw)
      if abs(at.x - lastPose.x) + abs(at.y - lastPose.y) + abs(at.z - lastPose.z) > 1e-5 {
        lastPose = at
        lastMove = now
      }
      var head: Head?
      if t.hasHead {
        head = Head(
          x: t.scannerX, y: t.scannerY, bearing: t.head, bin: t.bin, bins: Int(t.bins), rpm: t.rpm,
          spinning: t.spinning)
      }
      return Shown(
        x: t.x, y: t.y, yaw: t.yaw, z: t.floorZ + t.z, roll: t.roll, pitch: t.pitch,
        lensZ: t.hasHead ? t.scannerZ : nil, live: true, head: head, truth: t)
    }
    guard let sample = glide.shown(at: now) else { return nil }
    let p = sample.pose
    return Shown(x: p.x, y: p.y, yaw: p.z, z: 0, roll: 0, pitch: 0, lensZ: nil, live: false, head: nil)
  }

  /// Whether the robot, the follow camera or (when `beam`) the scanner's
  /// beam is still changing. The scene renders continuously while it is.
  func moving(at now: Double = CACurrentMediaTime(), beam: Bool = false) -> Bool {
    _ = shown(at: now, beam: beam)
    lock.lock()
    defer { lock.unlock() }
    if reader != nil, lastRun != nil {
      if now - lastMove < Self.quiet { return true }
      return beam && now - lastChange < Self.quiet && lastBeamSpins
    }
    return glide.shown(at: now)?.moving ?? false
  }

  private var lastBeamSpins: Bool {
    guard let t = reader?.read() else { return false }
    return t.hasHead && t.spinning
  }
}
