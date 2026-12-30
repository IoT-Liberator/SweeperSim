// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Where the simulation truly is, as the scene draws it: a truth row in the
/// MCU's ticks, with the run it belongs to.
struct BrushTruth: Equatable, Sendable {
  var run: UInt32 = 0
  var sequence: UInt64 = 0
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

  var hasHead: Bool { flags & 1 != 0 }
  var spinning: Bool { flags & 2 != 0 }
}

/// What a run's reading thread last read of the states that change faster than
/// the window is told: any thread takes them, without waiting for the engine.
/// It also holds what the window wants read.
final class Snapshots: @unchecked Sendable {
  private let lock = NSLock()
  private var heldTruth: BrushTruth?
  private var heldLive: sweepersim_live_v1?
  private var heldPhysics: PhysicsV1?
  private var skin = [Float]()
  private var skinRevision = 0
  private var hurried = false
  private var skinWanted = false
  private var cloudWanted = false
  /// Where the floor's brushes collect the true poses.
  private var brushes: BrushSamples?
  /// The runtime the run loaded, for the preview of its scene.
  private let runtime: NativeRuntime?

  init(runtime: NativeRuntime? = nil, brushes: BrushSamples? = nil) {
    self.runtime = runtime
    self.brushes = brushes
  }

  private func locked<T>(_ body: () -> T) -> T {
    lock.lock()
    defer { lock.unlock() }
    return body()
  }

  var truth: BrushTruth? { locked { heldTruth } }
  var live: sweepersim_live_v1? { locked { heldLive } }
  var physics: PhysicsV1? { locked { heldPhysics } }

  func tell(truth: BrushTruth) {
    let brushes = locked {
      heldTruth = truth
      return self.brushes
    }
    brushes?.record(truth)
  }
  func tell(live: sweepersim_live_v1) { locked { heldLive = live } }
  func tell(physics: PhysicsV1) { locked { heldPhysics = physics } }
  func tell(skin triangles: [Float]) {
    locked {
      skin = triangles
      skinRevision += 1
    }
  }

  /// A command has been done: what it left is wanted at once.
  func hurry() { locked { hurried = true } }
  /// Whether `hurry` was called since the last look.
  func takeHurry() -> Bool {
    locked {
      defer { hurried = false }
      return hurried
    }
  }

  var wantsSkin: Bool {
    get { locked { skinWanted } }
    set { locked { skinWanted = newValue } }
  }

  var wantsCloud: Bool {
    get { locked { cloudWanted } }
    set { locked { cloudWanted = newValue } }
  }

  /// The soft bodies' triangles, ten floats each, if the run has told them.
  func skinTriangles() -> (revision: Int, data: [Float]) { locked { (skinRevision, skin) } }

  /// The scene's preview as the run's own runtime loads it.
  func preview(_ preview: NativeRuntime.SoftPreview) throws -> [Float] {
    guard let runtime else { return preview.triangles }
    return try runtime.softPreview(preview)
  }
}
