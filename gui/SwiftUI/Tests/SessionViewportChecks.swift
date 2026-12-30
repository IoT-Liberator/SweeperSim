// SPDX-License-Identifier: Apache-2.0
import Foundation
import simd

extension SessionChecks {
  /// Follow mode keeps the lens and overlays aligned with the pose presented
  /// by the render loop, even when SwiftUI redraws hold an older pose sample.
  /// A camera driven by that sample alone quantifies the resulting drift.
  @MainActor static func checkFollowFrames() throws {
    let speed = 0.3  // m/s
    struct Lcg {
      var state: UInt64
      mutating func next() -> Double {
        state = state &* 6364136223846793005 &+ 1442695040888963407
        return Double(state >> 11) / Double(1 << 53)
      }
    }
    func pose(_ turning: Bool, _ t: Double) -> (x: Double, y: Double, yaw: Double) {
      guard turning else { return (speed * t, 0, 0) }
      let r = speed / 0.5
      return (r * sin(0.5 * t), r * (1 - cos(0.5 * t)), 0.5 * t)
    }
    let pan = SIMD2(0.4, -0.25)  // the user's pan: the camera's centre against the robot
    var report = [String]()
    for (name, turning, pace) in [("straight 0.3 m/s", false, 1.0), ("turn", true, 1.0), ("straight at pace 0.3", false, 0.3)] {
      var rng = Lcg(state: 11)
      var sampleT = 0.0  // virtual time of the POSE sample SwiftUI holds
      var presented: PoseSource.Shown?
      var worstPresented = 0.0, worstSampleDrift = 0.0, sumSampleDrift = 0.0, updates = 0.0, worstOverlay = 0.0
      var sampleDrifts = [Double]()
      var wall = 0.0
      var virtual = 0.0
      for f in 1..<600 {
        let dt = 1.0 / 60 + (rng.next() - 0.5) * 0.002
        wall += dt
        // The engine's newest snapshot at this frame: virtual time arrives in
        // jittered, bursty amounts, never ahead of the pace.
        virtual = min(virtual + dt * pace * (0.4 + 1.2 * rng.next()), wall * pace)
        let truth = pose(turning, virtual)
        // POSE samples: one per 0.2 s of virtual time, held until the next.
        if virtual - sampleT >= 0.2 { sampleT = (virtual / 0.2).rounded(.down) * 0.2 }
        let sample = pose(turning, sampleT)
        let sampleXY = SIMD2(sample.x, sample.y)
        let sampleCentre = sampleXY + pan  // SceneProjection: the follow centre, pan applied
        let shown = PoseSource.Shown(
          x: truth.x, y: truth.y, yaw: truth.yaw, z: 0, roll: 0, pitch: 0, lensZ: nil, live: true, head: nil)
        // The render loop: the lens is the sample's camera plus the shift,
        // and records what it presented for the overlays.
        let layout = FrameLayout(shown: shown, sample: sampleXY, follows: true)
        let lens = sampleCentre + layout.cameraShift
        presented = shown
        let truthCentre = SIMD2(truth.x, truth.y) + pan
        worstPresented = max(worstPresented, simd_length(lens - truthCentre))
        // At each SwiftUI redraw, measure how far a lens driven by the
        // held sample would deviate from the presented pose.
        let redraw = f % 4 == 0
        if redraw {
          let deviation = simd_length(sampleCentre - truthCentre)
          worstSampleDrift = max(worstSampleDrift, deviation)
          sumSampleDrift += deviation
          updates += 1
          if sampleDrifts.count < 12 { sampleDrifts.append(deviation * 1000) }
        }
        // The overlays take the shift from the presented state, which is the
        // one the lens was placed from in that frame.
        let overlay = FrameLayout(shown: presented, sample: sampleXY, follows: true)
        worstOverlay = max(worstOverlay, simd_length(overlay.cameraShift - layout.cameraShift))
        // Everything pose-dependent in the frame sits at the one position.
        precondition(layout.ring == SIMD2(layout.chassis.x, layout.chassis.y))
        // The robot against the camera: constant, in every frame.
        precondition(simd_length(SIMD2(layout.chassis.x, layout.chassis.y) - lens + pan) < 1e-9, name)
        // Not following (or from above with a fixed camera): the lens is the
        // sample's camera, whatever is presented.
        precondition(FrameLayout(shown: shown, sample: sampleXY, follows: false).cameraShift == .zero)
      }
      precondition(worstPresented < 1e-9, "\(name): the lens differs from the presented camera by \(worstPresented * 1000) mm")
      precondition(worstOverlay == 0)
      precondition(worstSampleDrift > 5e-3 || pace < 1, name)
      report.append(String(
        format: "%@: lens against the presented camera %.1e mm in every frame; the held sample: %.1f mm worst, %.1f mm mean over the 15 Hz redraw frames (sawtooth, first ones: %@)",
        name, worstPresented * 1000, worstSampleDrift * 1000, sumSampleDrift / max(updates, 1) * 1000,
        sampleDrifts.prefix(8).map { String(format: "%.0f", $0) }.joined(separator: " ")))
    }
    print("FOLLOW_FRAMES_OK")
    for line in report { print("  " + line) }
  }

  /// The lidar layers' place in depth (`LidarDepth`): the height, the bias
  /// and what each does to the picture. Pixels are not checked here.
  @MainActor static func checkLidarDepth() throws {
    // The scanner's own figure first, then the model's, then the assumed one.
    precondition(LidarDepth.height(measured: 0.0885, described: 0.088) == 0.0885)
    precondition(LidarDepth.height(measured: nil, described: 0.088) == 0.088)
    precondition(LidarDepth.height(measured: nil, described: nil) == LidarDepth.assumedHeight)
    precondition(LidarDepth.height(measured: .nan, described: -1) == LidarDepth.assumedHeight)
    // The isometric camera of `SceneProjection` at each of its four quarters.
    let e = atan(1 / 2.0.squareRoot())
    for quarter in 0..<4 {
      let a = Double.pi / 4 + Double(quarter) * Double.pi / 2
      let right = SIMD3(cos(a), sin(a), 0)
      let up = SIMD3(-sin(a) * sin(e), cos(a) * sin(e), cos(e))
      let back = SIMD3(sin(a) * cos(e), -cos(a) * cos(e), sin(e))
      let depth = LidarDepth(height: 0.088, toCamera: back, overhead: false)
      precondition(depth.testsPoints && abs(simd_length(back) - 1) < 1e-12)
      // The lift changes the depth and nothing on the screen.
      for bias in [LidarDepth.lineBias, 0.03, 0.05] {
        let p = SIMD3(3.2, 7.1, 0.088), q = p + depth.lift(bias)
        precondition(abs(simd_dot(p, right) - simd_dot(q, right)) < 1e-12)
        precondition(abs(simd_dot(p, up) - simd_dot(q, up)) < 1e-12)
        precondition(abs(simd_dot(q, back) - simd_dot(p, back) - bias) < 1e-12)
      }
      // A marker is a square facing the camera, at one depth, 2 radii wide.
      let r = 1 / 155.0 * 2.5
      let corners = depth.marker(at: SIMD3(3.2, 7.1, 0.088), radius: r, right: right, up: up)
      precondition(corners.count == 4)
      let depths = corners.map { simd_dot($0, back) }
      precondition(depths.allSatisfy { abs($0 - depths[0]) < 1e-12 })
      precondition(abs(simd_dot(corners[1] - corners[0], right) - 2 * r) < 1e-12)
      precondition(abs(simd_dot(corners[3] - corners[0], up) - 2 * r) < 1e-12)
      // Seen from the camera, a marker centred on a vertical face turned to
      // it lies wholly in front of that face, whichever of the four walls
      // faces it: no half of it disappears into the wall.
      let bias = LidarDepth.pointBias(radius: r)
      for n in [SIMD3(1.0, 0, 0), SIMD3(-1.0, 0, 0), SIMD3(0, 1.0, 0), SIMD3(0, -1.0, 0)]
      where simd_dot(n, back) > 0 {
        let hit = SIMD3(3.2, 7.1, 0.088)
        for c in corners {
          precondition(simd_dot(n, c - hit) > 0, "quarter \(quarter) face \(n): a corner is behind its face")
        }
      }
      // A body of any thickness in front of the point still hides it: the
      // point is lifted by less than the thinnest wall (5 cm) along the view.
      precondition(bias <= 0.05 && LidarDepth.lineBias < 0.05)
    }
    // The bias follows the marker's size within its limits.
    precondition(LidarDepth.pointBias(radius: 0.001) == 0.02 && LidarDepth.pointBias(radius: 1) == 0.05)
    precondition(abs(LidarDepth.pointBias(radius: 0.016) - 0.0352) < 1e-12)
    // Straight above, nothing is tested and the marker is the flat square.
    precondition(LidarDepth.isOverhead(elevation: .pi / 2) && !LidarDepth.isOverhead(elevation: e))
    let top = LidarDepth(height: 0.088, toCamera: SIMD3(0, 0, 1), overhead: true)
    precondition(!top.testsPoints)
    let flat = top.marker(at: SIMD3(1, 2, 0.088), radius: 0.01, right: SIMD3(1, 0, 0), up: SIMD3(0, 1, 0))
    precondition(flat.map { $0.x } == [0.99, 1.01, 1.01, 0.99] && flat.map { $0.y } == [1.99, 1.99, 2.01, 2.01])
    precondition(flat.allSatisfy { $0.z > 0.088 })
    print("LIDAR_DEPTH_OK height choice, bias along the view, markers in front of faces, top view flat")
  }

  /// The scene view's smoothing without a run: interpolation of a pose that
  /// arrives in steps, and the source's choice of it.
  @MainActor static func checkSmoothing() throws {

    // A pose every 0.2 s of wall time: shown one sample behind, gliding.
    var glide = PoseGlide()
    precondition(glide.shown(at: 0) == nil)
    for k in 0..<6 { glide.push(SIMD3(Double(k) * 0.06, 0, 0), at: 10 + Double(k) * 0.2) }
    precondition(abs(glide.interval - 0.2) < 1e-9)
    // Between the pushes at 10.8 (x 0.24) and 11.0 (x 0.30): 0.1 s after the
    // push at 10.8 the display is half way from 0.18 to 0.24.
    let a = glide.shown(at: 11.0 + 0.1 - 0.2)!
    precondition(a.moving)
    precondition(abs(a.pose.x - 0.21) < 1e-9, "\(a.pose)")
    // Monotonic and continuous across 60 frames, 1/60 s apart.
    var previous = -1.0
    for f in 0...60 {
      let p = glide.shown(at: 10.4 + Double(f) / 60 * 0.6)!.pose.x
      precondition(f == 0 || (p >= previous && p - previous < 0.06 / 12 + 1e-9))
      previous = p
    }
    // No newer sample: it holds at the latest and reports itself still.
    let held = glide.shown(at: 11.0 + 0.2 + 5)!
    precondition(!held.moving && held.pose.x == 0.3)
    // A pause, then one sample: the glide starts where the display held and
    // has its normal length, not the length of the pause.
    glide.push(SIMD3(0.36, 0, 0), at: 41.0)
    let resumed = glide.shown(at: 41.0)!
    precondition(abs(resumed.pose.x - 0.30) < 1e-9 && resumed.moving)
    precondition(abs(glide.shown(at: 41.1)!.pose.x - 0.33) < 1e-9)
    // The heading turns the short way round the circle.
    var turning = PoseGlide()
    turning.push(SIMD3(0, 0, 3.0), at: 0)
    turning.push(SIMD3(0.01, 0, -3.0), at: 0.2)
    let mid = turning.shown(at: 0.3)!.pose.z
    precondition(abs(abs(mid) - Double.pi) < 0.2 && abs(mid) > 3.0 - 1e-9 || mid > 3.0, "\(mid)")
    // A jump snaps.
    glide.push(SIMD3(25, 3, 1), at: 42)
    precondition(glide.samples.count == 1 && glide.shown(at: 42)!.pose == SIMD3(25, 3, 1))
    precondition(glide.shown(at: 42)!.moving == false)
    glide.reset()
    precondition(glide.shown(at: 43) == nil)

    // The source: with no engine snapshot it shows the glide; a new scene
    // or no pose at all starts afresh.
    let source = PoseSource()
    precondition(source.shown(at: 1) == nil && !source.moving(at: 1))
    source.push([1, 2, 0.5], scene: "a", at: 1)
    source.push([1.06, 2, 0.5], scene: "a", at: 1.2)
    precondition(source.moving(at: 1.3) && source.shown(at: 1.3)?.live == false)
    precondition(!source.moving(at: 3))
    source.push([1.06, 2, 0.5], scene: "b", at: 3.1)
    precondition(source.shown(at: 3.1)?.x == 1.06 && !source.moving(at: 3.1))
    source.push(nil, scene: "b", at: 3.2)
    precondition(source.shown(at: 3.2) == nil)
    print("SMOOTH_OK glide, hold, pause, arc, snap, source")

    // Whoever tells the true place is followed, and left for the next.
    let told = MadeUpPlace(BrushTruth(run: 1, sequence: 1, x: 3, y: 4))
    source.attach(told)
    let shown = source.shown(at: 4)
    precondition(shown?.live == true && shown?.x == 3 && shown?.y == 4)
    source.attach(nil)
    precondition(source.shown(at: 4) == nil)
    print("TRUE_PLACE_OK a made-up place is shown, and none once let go")
  }

  private final class MadeUpPlace: TruePlace {
    let truth: BrushTruth?
    init(_ place: BrushTruth) { truth = place }
  }

  /// A map as the engine hands it over: the head, the cells and the room
  /// labels.
  static func mapBlock(_ head: sweepersim_map_v1, cells: [[UInt8]] = [], rooms: [sweepersim_room_v1] = []) -> [UInt8] {
    var head = head
    head.rooms = UInt32(rooms.count)
    var block = withUnsafeBytes(of: head) { Array($0) }
    block += cells.flatMap { $0 }
    for room in rooms { withUnsafeBytes(of: room) { block += $0 } }
    return block
  }

  /// The robot's map and path become the model the inset and the overlay draw.
  @MainActor static func checkRobotMap() async throws {
    func near(_ a: Double, _ b: Double, _ tolerance: Double = 1e-9) -> Bool { abs(a - b) <= tolerance }
    var map = RobotMapModel()
    var head = sweepersim_map_v1()
    head.ns = 10_000_000_000
    head.status = SWEEPERSIM_MAP_OK
    // A 3 x 2 box at column 510, row 600: free, wall, free; free, unknown, other.
    (head.left, head.bottom, head.cell, head.width, head.height) = (-0.1, 4.4, 0.05, 3, 2)
    let cells: [[UInt8]] = [[2, 0], [1, 0], [2, 0], [2, 0], [0, 0], [3, 0]]
    map.take(block: mapBlock(head, cells: cells))
    let grid = map.grid!
    precondition((grid.cellMM, grid.width, grid.height, grid.walls, grid.free) == (50, 3, 2, 1, 3))
    precondition(grid.cells == [2, 1, 2, 2, 0, 3] && grid.t == 10 && map.gridRevision == 1 && map.fit == nil)
    precondition(grid.cornerMM == SIMD2(-100, 4400) && grid.centreMM(1, 1) == SIMD2(-25, 4475))
    precondition(map.status == .ok && map.pose?.valid == false && map.rooms == nil)
    // Another cell size, and a corner off its lattice, are kept as they are.
    var fine = RobotMapModel()
    var other = head
    (other.left, other.bottom, other.cell) = (-0.013, 0.004, 0.02)
    fine.take(block: mapBlock(other, cells: cells))
    let kept = fine.grid!.centreMM(1, 0)
    precondition(near(kept.x, 17) && near(kept.y, 14), "\(kept)")
    // The same cells again are no new grid; a pose and a fit arrive.
    (head.pose_valid, head.x, head.y, head.yaw) = (1, 1, -1.85, -1.5708)
    (head.pairs, head.fitted, head.angle, head.tx, head.ty) = (7, 1, .pi / 2, 3, 1)
    head.ns = 22_000_000_000
    map.take(block: mapBlock(head, cells: cells))
    map.take(path: [sweepersim_point_v1(x: 0, y: 0), sweepersim_point_v1(x: 1, y: -1.85)])
    precondition(map.gridRevision == 1 && map.time == 22 && map.pairCount == 7)
    precondition(map.path == [SIMD2(0, 0), SIMD2(1000, -1850)] && map.pose?.pathCount == 2)
    precondition(map.pose?.x == 1000 && map.pose?.y == -1850 && map.pose?.valid == true)
    let fit = map.fit!
    let corner = fit.scene(SIMD2(1000, -1850))
    precondition(near(corner.x, 4.85) && near(corner.y, 2))
    let carried = CGPoint(x: 1000, y: -1850).applying(fit.transform)
    precondition(near(carried.x, corner.x) && near(carried.y, corner.y))
    var unread = head
    unread.status = SWEEPERSIM_MAP_UNREADABLE
    withUnsafeMutableBytes(of: &unread.why) { $0.copyBytes(from: Array("busy".utf8)) }
    map.take(block: mapBlock(unread, cells: cells))
    precondition(map.status == .unreadable(reason: "busy") && map.grid == grid)
    var none = sweepersim_map_v1()
    none.status = SWEEPERSIM_MAP_NONE
    map.take(block: mapBlock(none))
    precondition(map.status == RobotMapStatus.none && map.grid == nil && map.pose?.valid == false && map.fit == nil)
    // A pose told before any map is the robot's.
    (none.pose_valid, none.x, none.y) = (1, 1, 2)
    map.take(block: mapBlock(none))
    precondition(map.status == RobotMapStatus.none && map.pose?.valid == true && map.pose?.x == 1000)
    let run = try await RobotRun.open()
    run.robotMap = map
    precondition(run.robotMap == map)
    run.clear()
    precondition(run.robotMap == RobotMapModel())
    print("ROBOT_MAP_OK grid 3x2 of 50 and 20 mm cells, pose, path, fit, unreadable and none")
  }
}

extension RobotMapModel {
  /// Take a map made up as one block: the head, a pair of bytes for each cell
  /// and the room labels.
  mutating func take(block: [UInt8]) {
    var head = sweepersim_map_v1()
    let headSize = MemoryLayout<sweepersim_map_v1>.size
    guard block.count >= headSize else { return }
    withUnsafeMutableBytes(of: &head) { $0.copyBytes(from: block[..<headSize]) }
    let count = Int(head.width) * Int(head.height), rooms = Int(head.rooms)
    let labelSize = MemoryLayout<sweepersim_room_v1>.stride
    guard block.count >= headSize + 2 * count + rooms * labelSize else {
      return take(head: head, classes: [], rooms: [], labels: [])
    }
    take(
      head: head, classes: (0..<count).map { block[headSize + 2 * $0] },
      rooms: (0..<count).map { block[headSize + 2 * $0 + 1] },
      labels: block.withUnsafeBytes { bytes in
        (0..<rooms).map {
          bytes.loadUnaligned(fromByteOffset: headSize + 2 * count + $0 * labelSize, as: sweepersim_room_v1.self)
        }
      })
  }
}
