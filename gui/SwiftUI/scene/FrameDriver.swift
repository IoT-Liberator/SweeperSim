// SPDX-License-Identifier: Apache-2.0
//! What the render thread places for every frame SceneKit draws.
import SceneKit
import SwiftUI
import simd

/// Places what moves with the robot, once per rendered frame: the chassis,
/// the joints of its model, the ring round it, the end of the trail, the follow camera and the
/// scanner's beam. It is SceneKit's render-loop delegate and `apply` runs only
/// from `renderer(_:updateAtTime:)`, on the render thread, for every frame
/// SceneKit draws (continuous or on demand): it is the one writer of these
/// nodes' position, orientation, transform and geometry. `drawFrame` (main
/// thread) only hands over a `Config` with `configure` and, when idle,
/// requests a frame. `apply` reads the pose from `PoseSource` (which locks)
/// and writes inside one transaction, so a frame never has the chassis and its
/// ring or tail in different places. The sample-rate layers (rays, hits, fan,
/// stored trail) are written by `drawFrame` alone.
final class FrameDriver: NSObject, SCNSceneRendererDelegate, @unchecked Sendable {
  struct Config {
    /// The camera as the view computed it, for the pose it was sampled at.
    var camera = matrix_identity_float4x4
    /// What the robot's joints are posed from.
    var feed: RigFeed?
    var follows = false
    var sample = SIMD2<Double>.zero
    /// The last stored trail point, to draw the trail on to the robot.
    var tailStart: SIMD2<Double>?
    var trailWidth = 0.017
    var tailMaterial: SCNMaterial?
    /// The scanner's beam at the head's true angle, with the length the
    /// last sweep measured in that direction.
    var showBeam = false
    var beamMaterial: SCNMaterial?
    var beamWidth = 0.01
    var lengths = [Float]()
    /// Set once `drawFrame` has given the camera and the sample it was made for.
    var configured = false
    /// The sweep's height when the snapshot has none, and the lift towards
    /// the camera that every lidar vertex gets (see LidarDepth).
    var lensHeight = LidarDepth.assumedHeight
    var lift = SIMD3<Double>.zero
  }

  private let chassis, lens, ring, tail, beam: SCNNode
  private let lock = NSLock()
  private var config = Config()
  private var source: PoseSource?
  private var settling = false
  private var pose: ScenePose?
  private var onSettle: (@Sendable () -> Void)?

  init(chassis: SCNNode, lens: SCNNode, ring: SCNNode, tail: SCNNode, beam: SCNNode) {
    self.chassis = chassis
    self.lens = lens
    self.ring = ring
    self.tail = tail
    self.beam = beam
  }

  /// The next frame that finds nothing moving reports it again.
  func rearm() {
    lock.lock()
    settling = false
    lock.unlock()
  }

  func configure(_ new: Config, source: PoseSource?, onSettle: @escaping @Sendable () -> Void) {
    lock.lock()
    config = new
    self.source = source
    self.onSettle = onSettle
    settling = false
    lock.unlock()
  }

  /// The robot's model has been read: it is posed from now on.
  func stand(_ new: ScenePose) {
    lock.lock()
    pose = new
    settling = false
    lock.unlock()
  }

  /// Whether the joints have something new to show, for a view that is idle.
  func turning(_ truth: BrushTruth?) -> Bool {
    lock.lock()
    let pose = pose, feed = config.feed
    lock.unlock()
    return pose?.turning(truth, feed: feed) ?? false
  }

  /// Put everything in its place for `now`; whether anything still moves.
  /// Called only by `renderer(_:updateAtTime:)` (the render thread), never
  /// from the main thread, and not under a lock: the main thread's
  /// `SCNTransaction.commit` waits for the lock the render thread holds
  /// while it calls the delegate.
  private func apply(at now: Double) -> Bool {
    lock.lock()
    let c = config
    let source = source
    let pose = pose
    lock.unlock()
    if !c.configured { return source?.moving(at: now, beam: c.showBeam) ?? false }
    // One presented state feeds every layer of the frame, and the overlays
    // SwiftUI draws over it (see FrameLayout).
    let shown = source?.shown(at: now, beam: c.showBeam)
    source?.record(shown)
    let layout = FrameLayout(shown: shown, sample: c.sample, follows: c.follows)
    let x = layout.ring.x
    let y = layout.ring.y
    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    chassis.simdPosition = vec(layout.chassis)  // `z` counts from the scene's floor
    if let shown {
      let turn = simd_quatf(angle: Float(shown.yaw), axis: Vec(0, 0, 1))
      let tilt = simd_quatf(angle: Float(shown.pitch), axis: Vec(0, 1, 0))
        * simd_quatf(angle: Float(shown.roll), axis: Vec(1, 0, 0))
      chassis.simdOrientation = turn * tilt
    }
    ring.simdPosition = vec(x, y, 0)
    // The camera is written here and nowhere else, from the same presented
    // state as the chassis, in the same transaction.
    var m = c.camera
    m.columns.3.x += Float(layout.cameraShift.x)
    m.columns.3.y += Float(layout.cameraShift.y)
    lens.simdTransform = m
    var mesh = Mesh()
    if let start = c.tailStart, hypot(x - start.x, y - start.y) < 1 {
      mesh.stroke(start.x, start.y, x, y, c.trailWidth, 0.018)
    }
    tail.geometry = c.tailMaterial.flatMap { mesh.geometry($0) }
    var beamMesh = Mesh()
    if c.showBeam, let head = shown?.head, head.bins > 0, !c.lengths.isEmpty {
      let length = Double(c.lengths[min(c.lengths.count - 1, Int(head.bin.rounded()) % head.bins)])
      // The head turns in the robot's own plane, which tilts with it.
      let along = SIMD3<Double>(chassis.simdOrientation.act(Vec(Float(cos(head.bearing)), Float(sin(head.bearing)), 0)))
      let lens = SIMD3(head.x, head.y, shown?.lensZ ?? c.lensHeight) + c.lift
      if length > 0.15 { beamMesh.stroke(lens + along * 0.15, lens + along * length, c.beamWidth) }
    }
    beam.geometry = c.beamMaterial.flatMap { beamMesh.geometry($0) }
    let jointsMoving = pose?.draw(c.feed, truth: shown?.truth, live: shown?.live == true, at: now) ?? false
    SCNTransaction.commit()
    return source?.moving(at: now, beam: c.showBeam) == true || jointsMoving
  }

  func renderer(_ renderer: SCNSceneRenderer, updateAtTime time: TimeInterval) {
    if apply(at: CACurrentMediaTime()) { return }
    lock.lock()
    let post = settling ? nil : onSettle
    settling = true
    lock.unlock()
    post?()
  }
}
