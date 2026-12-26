// SPDX-License-Identifier: Apache-2.0
import AppKit
import Combine
import Foundation
import Synchronization
import Observation
import simd

/// Runs the production Swift session against the worker packaged for the GUI.
@main
struct SessionChecks {
  /// The consoles keep their newest lines and count all of them, the scanner
  /// follows what it is told, and a stationary robot still takes newer beams.
  @MainActor static func checkConsolesAndScanner(api: TraceLibrary) {
    let count = 100_003
    var told = RunUpdate()
    for i in 0..<count {
      told.linux.append("Linux \(i)")
      told.mcu.append("MCU \(i)")
    }
    let linux = ((count - 512)..<count).map { "Linux \($0)" }
    let mcu = ((count - 512)..<count).map { "MCU \($0)" }
    precondition(told.linux.total == count && told.linux.lines == linux && told.mcu.lines == mcu)
    let run = RobotRun()
    run.apply(told)
    precondition(run.log == linux && run.mcuLog == mcu)
    precondition(run.logRevision == count && run.mcuLogRevision == count)
    var next = RunUpdate()
    next.linux.append("next")
    next.mcu.append("next MCU")
    run.apply(next)
    precondition(run.logRevision == count + 1 && run.mcuLogRevision == count + 1)
    precondition(run.log == Array(linux.dropFirst()) + ["next"])
    precondition(run.mcuLog == Array(mcu.dropFirst()) + ["next MCU"])
    print("CONSOLES_OK \(count) lines, 512 kept a console")

    precondition(run.scanner == nil)
    var scan = RunUpdate()
    scan.scanner = .turning(rpm: 300.02)
    scan.beams = [beam(1, 10), beam(2, 11)]
    scan.led = 40
    run.apply(scan)
    precondition(run.scanner == .turning(rpm: 300.02) && run.scanBeams.count == 2 && run.liveLedPwmPct == 40)
    var stop = RunUpdate()
    stop.scanner = .stopped
    stop.beams = []
    run.apply(stop)
    precondition(run.scanner == .stopped && run.scanBeams.isEmpty)
    let stationary = ScanHistory(api: api)
    stationary.setTrail([.zero])
    stationary.setBeams([beam(10, 0), beam(369, 359)])
    precondition(stationary.last?.bin == 359 && stationary.last?.tick == 369)
    stationary.setBeams([beam(370, 0, 2), beam(369, 359)])
    precondition(stationary.trail.count == 1 && stationary.beams.map(\.bin) == [0, 359])
    precondition(stationary.last?.bin == 0 && stationary.last?.tick == 370)
    precondition(stationary.beams[0].distance == 2)
    print("LIDAR_STATIONARY_OK 359 -> 0, newer tick retained")
  }

  /// An export is written off the main thread, and one that cannot be written
  /// says so in a sentence that names it as the export.
  @MainActor static func checkCSVWrite() async {
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent("csv-\(UUID().uuidString)")
    try! FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(at: folder) }
    let file = folder.appendingPathComponent("a.csv")
    let written = await writeCSV("tick\n1\n", to: file)
    precondition(written == nil && (try? String(contentsOf: file, encoding: .utf8)) == "tick\n1\n")
    let failed = await writeCSV("tick\n", to: folder.appendingPathComponent("missing/a.csv"))
    precondition(failed?.hasPrefix(L.errorCsv(detail: "")) == true, failed ?? "a failed export is silent")
    print("CSV_WRITE_OK")
  }

  static func beam(_ tick: UInt64, _ bin: Int, _ metres: Double = 1) -> Beam {
    Beam(tick: tick, bin: bin, ox: 0, oy: 0, x: metres, y: 0, distance: metres)
  }

  /// Whether `change` has a view that did `read` built again.
  @MainActor static func rebuilds(_ read: () -> Void, _ change: () -> Void) -> Bool {
    nonisolated(unsafe) var told = false
    withObservationTracking(read) { told = true }
    change()
    return told
  }

  /// After the start, the session screen and a change of robot ask the engine
  /// for no robot: each read blocked the window.
  @MainActor static func checkRobotsReadOnce() throws {
    _ = RobotChoice.all
    let engine = RobotCatalog.library
    RobotCatalog.library = URL(fileURLWithPath: "/nowhere/libsweepersim_engine.dylib")
    defer { RobotCatalog.library = engine }
    let robots = RobotChoice.all
    precondition(robots.allSatisfy { $0.engine != nil }, "The engine was asked for the robots again")
    for robot in robots { _ = try RobotCatalog.geometry(of: robot.value).get() }
    print("ROBOTS_READ_ONCE_OK \(robots.count) robots and their figures from the first read")
  }

  /// The run hands the window an update every 50 ms. A view is built again for
  /// what it has read and for nothing else.
  @MainActor static func checkQuietRun(api: TraceLibrary) {
    let run = RobotRun(trace: api)
    func pose() -> RunUpdate {
      var update = RunUpdate()
      update.pose = sweepersim_pose_v1(ns: 0, x: 1, y: 2, yaw: 0)
      return update
    }
    func sweep(_ tick: UInt64) -> RunUpdate {
      var update = RunUpdate()
      update.beams = [beam(tick, 10, Double(tick))]
      return update
    }
    run.apply(pose())
    run.apply(sweep(1))
    func all() {
      _ = (run.phase, run.failure, run.log, run.mcuLog, run.virtualSeconds, run.effectiveSpeed, run.livePose?.x)
      _ = (run.poseTrail, run.scanBeams, run.scanner, run.robotMap, run.mcuRecording.total, run.traceGaps)
    }
    precondition(!rebuilds(all) { run.apply(RunUpdate()) }, "An empty update rebuilt a view")
    precondition(!rebuilds({ _ = run.livePose?.x }) { run.apply(pose()) }, "A standing robot rebuilt a view of its pose")
    precondition(rebuilds({ _ = run.scanBeams }) { run.apply(sweep(2)) })
    precondition(
      !rebuilds({ _ = (run.phase, run.log, run.hasPose, run.scanBeamCount) }) { run.apply(sweep(3)) },
      "A sweep rebuilt views that do not show it")
    var event = RunUpdate()
    event.transfers = [TraceLibrary.Row(tick: 100, channel: 8, a: 1, b: 0)]
    precondition(rebuilds({ _ = run.mcuRecording }) { run.apply(event) }, "A transfer did not reach its view")
    print("QUIET_RUN_OK a view is built again for what it reads, and for nothing else")
  }

  /// The pin channels' names as the analyzer's lanes take them, and the
  /// recording of the Linux serial lines and the panel keys.
  @MainActor static func checkPinChannels(api: TraceLibrary) throws {
    let named: [(String, Channel?)] = [
      ("mcu.usart1.tx", .console), ("mcu.usart2.rx", .rx), ("mcu.imu.drdy", .drdy), ("panel.keys", .keys),
      ("bumpers", .bumper), ("ap.uart0.tx", .uart0Tx), ("ap.scanner", .scanner), ("ap.two_wire", nil),
      ("ap.two.spi22", nil),
    ]
    for (name, channel) in named { precondition(RunTranslation.channel(name) == channel, name) }
    let run = RobotRun(trace: api)
    var update = RunUpdate()
    update.transfers = [
      [100, 8, 1, 0], [200, 1, 65, 0], [300, 8, 0, 0], [700, 10, 76, 0], [790, 11, 13, 0], [3000, 12, 250, 22],
      [3100, 12, 250, 200], [3200, 10, 10, 0],
    ].map { TraceLibrary.Row(tick: $0[0], channel: $0[1], a: $0[2], b: $0[3]) }
    run.apply(update)
    let rec = run.mcuRecording
    precondition(rec.total == 8 && rec.count(.keys) == 2 && rec.count(.console) == 1)
    precondition(rec.count(.uart0Tx) == 2 && rec.count(.uart0Rx) == 1 && rec.count(.scanner) == 2)
    precondition(rec.channels[.scanner]!.map(\.b) == [22, 200] && rec.channels[.scanner]!.allSatisfy { $0.a == 250 })
    precondition(rec.channels[.uart0Tx]!.map(\.a) == [76, 10] && rec.channels[.uart0Rx]!.first?.tick == 790)
    precondition(rec.channels[.keys]!.map(\.a) == [1, 0] && Channel.keys.level && !Channel.scanner.level)
    let csv = try api.transfersCSV(rec.channels[.scanner]!)
    precondition(csv.contains(",LiDAR UART,FA,22\n"))
    // A span that was not recorded has its own row, between the transfers.
    var gaps = TraceGaps()
    gaps.stop(at: 144)
    gaps.start(at: 216)
    let marked = try api.transfersCSV(rec.channels[.keys]!, gaps: gaps).split(separator: "\n").dropFirst()
    precondition(
      marked.map { String($0) } == [
        "100,0.001389,Buttons A·B·C,01,", "144,0.002000,Not recorded,216,", "300,0.004167,Buttons A·B·C,00,",
      ], "\(marked)")
    print("PIN_CHANNELS_OK names, recording of uart0 tx/rx, scanner bursts and keys")
  }

  @MainActor static func checkTraceRetention(api: TraceLibrary) throws {
    let tape = Recording(api: api)
    tape.limit = 4
    tape.wide = true
    tape.append(rows: rows((0..<6).map { [100, 2, UInt64($0), 0] }))
    precondition(tape.all.map(\.id) == [4,5] && tape.channels[.tx]!.map(\.id) == [4,5])
    tape.append(rows: rows([[100,9,3,0], [100,9,1,0]]))
    precondition(tape.channels[.bumper]!.map(\.a) == [3,1] && tape.count(.tx) == 2)
    tape.append(rows: rows([[100,1,65,0], [100,1,13,0], [100,1,10,0], [100,1,66,0], [100,12,249,230]]))
    precondition(tape.all.map(\.id) == [11,12] && tape.count(.bumper) == 0 && tape.count(.tx) == 0)
    tape.append(rows: rows([[101,1,67,0], [101,1,10,0]]))
    precondition(tape.all.count == tape.channels.values.reduce(0) { $0 + $1.count })
    let last = Recording(api: api)
    last.limit = 1
    last.append(rows: rows([[100,2,1,0], [100,4,0,1]]))
    precondition(last.total == 2 && last.all.count == last.channels.values.reduce(0) { $0 + $1.count })
    print("TRACE_RETENTION_OK same-tick 2/2, stable IDs and bumper")
  }

  static func rows(_ rows: [[UInt64]]) -> [TraceLibrary.Row] {
    rows.map { TraceLibrary.Row(tick: $0[0], channel: $0[1], a: $0[2], b: $0[3]) }
  }

  /// Follow mode, frame by frame: who writes the camera, and from what. The
  /// render loop writes the lens every frame from the presented state; a
  /// SwiftUI redraw (`updateNSView`, 15 times a second or more while a run
  /// reports, holding a POSE sample up to 0.2 s old) must only record its
  /// camera. The removed behaviour (`drawFrame` writing `cam.matrix` to the
  /// lens itself, from the sample) is reproduced as `legacy` to show what the
  /// owner saw. The real placement is `FrameLayout`, used by the render loop
  /// and by the overlays.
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
      var worstFixed = 0.0, worstLegacy = 0.0, sumLegacy = 0.0, updates = 0.0, worstOverlay = 0.0
      var legacyDeviations = [Double]()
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
        worstFixed = max(worstFixed, simd_length(lens - truthCentre))
        // A SwiftUI redraw every 4th frame (about 15 Hz) between render
        // frames. Now it records and does not write; the removed code wrote
        // `sampleCentre` to the lens, and that frame was drawn from it.
        let redraw = f % 4 == 0
        if redraw {
          let legacy = sampleCentre
          let deviation = simd_length(legacy - truthCentre)
          worstLegacy = max(worstLegacy, deviation)
          sumLegacy += deviation
          updates += 1
          if legacyDeviations.count < 12 { legacyDeviations.append(deviation * 1000) }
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
      precondition(worstFixed < 1e-9, "\(name): the lens differs from the presented camera by \(worstFixed * 1000) mm")
      precondition(worstOverlay == 0)
      precondition(worstLegacy > 5e-3 || pace < 1, name)
      report.append(String(
        format: "%@: lens against the presented camera %.1e mm in every frame; the removed write: %.1f mm worst, %.1f mm mean over the 15 Hz redraw frames (sawtooth, first ones: %@)",
        name, worstFixed * 1000, worstLegacy * 1000, sumLegacy / max(updates, 1) * 1000,
        legacyDeviations.prefix(8).map { String(format: "%.0f", $0) }.joined(separator: " ")))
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
      let corners = depth.marker(x: 3.2, y: 7.1, radius: r, right: right, up: up)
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
    let flat = top.marker(x: 1, y: 2, radius: 0.01, right: SIMD3(1, 0, 0), up: SIMD3(0, 1, 0))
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
  @MainActor static func checkRobotMap() {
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
    precondition((grid.x, grid.y, grid.width, grid.height, grid.walls, grid.free) == (510, 600, 3, 2, 1, 3))
    precondition(grid.cells == [2, 1, 2, 2, 0, 3] && grid.t == 10 && map.gridRevision == 1 && map.fit == nil)
    precondition(grid.cornerMM == SIMD2(-100, 4400) && grid.centreMM(1, 1) == SIMD2(-25, 4475))
    precondition(map.status == .ok && map.pose?.valid == false && map.rooms == nil)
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
    precondition(map.status == RobotMapStatus.none && map.grid == nil && map.pose == nil && map.fit == nil)
    let run = RobotRun()
    var told = RunUpdate()
    told.map = map
    run.apply(told)
    precondition(run.robotMap == map)
    run.clear()
    precondition(run.robotMap == RobotMapModel())
    print("ROBOT_MAP_OK grid 3x2 at (510, 600), pose, path, fit, unreadable and none")
  }

  /// Scene files as the app reads them: optional members, a mesh named
  /// relative to the scene, its display file, the engine's command through the
  /// runtime library, a start pose of the app's own, the scene list with
  /// Open Scene… remembered, and the engine's refusal shown. Needs the runtime
  /// library, no firmware image.
  @MainActor static func checkScenes(runtime: URL) async throws {
    let fm = FileManager.default
    let directory = fm.temporaryDirectory.appendingPathComponent("scene checks \(UUID().uuidString)")
    try fm.createDirectory(at: directory, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: directory) }
    let grid = "######..##..######"
    func write(_ name: String, _ text: String) throws -> URL {
      let url = directory.appendingPathComponent(name)
      #if LOCAL_SCENE_FIXTURES
      // The test owns a fresh directory. On a restricted external volume,
      // Foundation cannot use its volume-wide item replacement directory.
      try Data(text.utf8).write(to: url)
      #else
      try text.write(to: url, atomically: true, encoding: .utf8)
      #endif
      return url
    }
    let members = #""width":6,"height":3,"cell":0.5,"grid":"\#(grid)""#
    let gridScene = try write(
      "grid.json",
      #"{"#
        + members
        + #","start":[1.25,0.75,0],"dockApproach":[1.75,0.75,1.5],"drop":[1.05,0.5,1.05,1.25],"wall":[1.5,0.75,0],"stairs":[1.5,0.75,3.141592653589793]}"#)
    let bare = try SceneFile.read(from: try write("bare.json", "{" + members + "}"))
    precondition(bare.name == "bare" && bare.start == [1.5, 0.75, 0] && bare.drop == nil)
    precondition(bare.wall == nil && bare.stairs == nil && bare.segments.isEmpty && bare.mesh == nil)
    let sceneFile = try SceneFile.read(from: gridScene)
    precondition(sceneFile.start == [1.25, 0.75, 0] && sceneFile.edge == [1.05, 0.5, 1.05, 1.25] && sceneFile.stairs?.count == 3)
    // A mesh named relative to the scene, its display file made for this
    // grid; the step edge is the mesh's business then.
    let triangle: [Float] = [0, 0, 0, 3, 0, 0, 3, 1.5, 0]
    let view = #"{"grid":"\#(grid)","groups":{"12345":\#(triangle)}}"#
    try fm.createDirectory(at: directory.appendingPathComponent("meshes"), withIntermediateDirectories: false)
    _ = try write("meshes/room.mesh.view", view)
    let meshScene = try write(
      "mesh scene.json", "{" + members + #","drop":[1.05,0.5,1.05,1.25],"mesh":"meshes/room.mesh"}"#)
    let drawn = try SceneFile.read(from: meshScene)
    precondition(drawn.mesh?.path == directory.appendingPathComponent("meshes/room.mesh").standardizedFileURL.path)
    precondition(drawn.meshView?.groups["12345"] == triangle && drawn.meshViewProblem == nil && drawn.edge == nil)
    // A display file for another grid, or none: the grid is drawn.
    _ = try write("meshes/other.mesh.view", #"{"grid":"..","groups":{}}"#)
    let other = try SceneFile.read(
      from: try write("other.json", "{" + members + #","mesh":"meshes/other.mesh"}"#))
    precondition(other.meshView == nil && other.meshViewProblem?.contains("another grid") == true)
    let missing = try SceneFile.read(
      from: try write("missing.json", "{" + members + #","mesh":"/nowhere/x.mesh"}"#))
    precondition(missing.meshView == nil && missing.meshViewProblem != nil && missing.mesh != nil)
    // A `view` member names the display file instead of `<mesh>.view`; the
    // engine takes the scene with it and with a `name`, and names neither.
    try fm.createDirectory(at: directory.appendingPathComponent("views"), withIntermediateDirectories: false)
    _ = try write("views/taller.view", view)
    let viewedScene = try write(
      "viewed.json", "{" + members + #","name":"Named house","mesh":"meshes/room.mesh","view":"views/taller.view"}"#)
    let viewed = try SceneFile.read(from: viewedScene)
    precondition(viewed.name == "Named house" && viewed.viewFile?.lastPathComponent == "taller.view")
    precondition(viewed.meshView?.groups["12345"] == triangle)
    // Without a mesh a view draws nothing: the grid is what the engine simulates.
    let viewOnly = try SceneFile.read(
      from: try write("view-only.json", "{" + members + #","view":"views/taller.view"}"#))
    precondition(viewOnly.mesh == nil && viewOnly.viewFile == nil && viewOnly.meshView == nil)
    // The bundle's scenes, the default first; Open Scene… adds one and both
    // the list and the choice are remembered.
    let bundleURL = directory.appendingPathComponent("Test.bundle")
    try fm.createDirectory(at: bundleURL.appendingPathComponent("Contents"), withIntermediateDirectories: true)
    let info: [String: Any] = [
      "CFBundleIdentifier": "org.iot-liberator.sweepersim.scene-checks",
      "DefaultScene": gridScene.path, "SceneReferences": [meshScene.path, gridScene.path],
    ]
    try PropertyListSerialization.data(fromPropertyList: info, format: .xml, options: 0)
      .write(to: bundleURL.appendingPathComponent("Contents/Info.plist"))
    let bundle = Bundle(url: bundleURL)!
    let suite = "org.iot-liberator.sweepersim.scene-checks.\(UUID().uuidString)"
    let defaults = UserDefaults(suiteName: suite)!
    defer { defaults.removePersistentDomain(forName: suite) }
    let library = SceneLibrary(bundle: bundle, defaults: defaults, environment: [:])
    let paths = { (lib: SceneLibrary) in lib.entries.map(\.url.path) }
    precondition(paths(library) == [gridScene.path, meshScene.path] && library.current?.path == gridScene.path)
    precondition(library.entries.map(\.title) == ["grid", "mesh scene"])
    library.open(viewedScene)
    precondition(library.entries.last?.title == viewedScene.deletingPathExtension().lastPathComponent)
    await library.refresh?.value
    precondition(library.entries.last?.title == "Named house")
    library.remove(viewedScene)
    let opened = directory.appendingPathComponent("bare.json")
    library.open(opened)
    precondition(library.current?.path == opened.path && library.entries.count == 3 && !library.entries[2].configured)
    let again = SceneLibrary(bundle: bundle, defaults: defaults, environment: [:])
    precondition(again.current?.path == opened.path && paths(again) == paths(library))
    again.select(meshScene)
    precondition(SceneLibrary(bundle: bundle, defaults: defaults, environment: [:]).current?.path == meshScene.path)
    again.open(opened)
    again.remove(opened)
    precondition(again.current?.path == gridScene.path && again.entries.count == 2)
    let unavailable = directory.appendingPathComponent("unavailable.json")
    again.open(unavailable)
    let restored = SceneLibrary(bundle: bundle, defaults: defaults, environment: [:])
    await restored.refresh?.value
    precondition(restored.current == gridScene && !paths(restored).contains(unavailable.path))
    again.open(viewedScene)
    again.remove(viewedScene)
    again.select(meshScene)
    await again.refresh?.value
    precondition(again.current == meshScene && !paths(again).contains(viewedScene.path))
    // Outside a bundle (these checks), the environment names the default.
    let empty = directory.appendingPathComponent("Empty.bundle")
    try fm.createDirectory(at: empty.appendingPathComponent("Contents"), withIntermediateDirectories: true)
    try PropertyListSerialization.data(
      fromPropertyList: ["CFBundleIdentifier": "org.iot-liberator.sweepersim.empty"], format: .xml, options: 0
    ).write(to: empty.appendingPathComponent("Contents/Info.plist"))
    let fallback = SceneLibrary(
      bundle: Bundle(url: empty)!, defaults: UserDefaults(suiteName: suite + ".empty")!,
      environment: ["SWEEPERSIM_SCENE": meshScene.path])
    defer { UserDefaults.standard.removePersistentDomain(forName: suite + ".empty") }
    precondition(paths(fallback) == [meshScene.path] && fallback.current?.path == meshScene.path)
    print("SCENES_OK optional members, relative mesh, its view or a named one, engine command, placed start, list with names remembered")
  }

  /// This short OEM capture has no reset. Its independent pin trace gives
  /// the exact timestamps at which the IMU latched the six register words.
  static func checkTelemetry(_ url: URL, drdy: [Transfer], keys: [Transfer]) throws {
    let data = try Data(contentsOf: url)
    let hz: UInt64 = 72_000_000
    var samples = [UInt64](), imu = [UInt64]()
    var keyTicks = [UInt64](), keyLevels = [UInt8]()
    var previousLevels: UInt32?
    data.withUnsafeBytes { (bytes: UnsafeRawBufferPointer) in
      func read<T: FixedWidthInteger & BitwiseCopyable>(_ type: T.Type, _ offset: Int) -> T {
        T(littleEndian: bytes.loadUnaligned(fromByteOffset: offset, as: type))
      }
      precondition(data.starts(with: "RSimTLM1".utf8) && data.suffix(8).elementsEqual("RSimIDX1".utf8))
      precondition(read(UInt32.self, 8) == UInt32(hz) && read(UInt32.self, 12) == 60)
      let entries = Int(read(UInt64.self, data.count - 16))
      let index = data.count - 16 - entries * 16
      var offset = 16, entry = 0
      var previous: UInt64?
      while offset < index {
        let kind = read(UInt16.self, offset)
        let length = Int(read(UInt16.self, offset + 2))
        let tick = read(UInt64.self, offset + 8)
        let body = offset + 16
        precondition(tick >= (previous ?? 0) && body + length <= index)
        if kind != 255 && previous.map({ $0 / hz }) != tick / hz {
          precondition(entry < entries && read(UInt64.self, index + entry * 16) == tick)
          precondition(read(UInt64.self, index + entry * 16 + 8) == UInt64(offset))
          entry += 1
        }
        switch kind {
        case 1:
          precondition(length == 560)
          // All three headers carry the same board tick in OEM mode.
          for start in [body, body + 232, body + 232 + 144] {
            precondition(read(UInt64.self, start + 24) == tick)
          }
          samples.append(tick)
        case 2:
          precondition(length == 12)
          imu.append(tick)
        case 3:
          precondition(length == 8)
          let changed = read(UInt32.self, body)
          let levels = read(UInt32.self, body + 4)
          if let previousLevels {
            precondition(changed != 0 && changed == (previousLevels ^ levels))
          } else {
            precondition(changed == 0x0fff_ffff)
          }
          if ((previousLevels ?? 0) ^ levels) & 7 != 0 {
            keyTicks.append(tick)
            keyLevels.append(UInt8(levels & 7))
          }
          previousLevels = levels
        case 255: precondition(length == 0 && body == index)
        default: preconditionFailure("Unexpected telemetry record \(kind)")
        }
        previous = tick
        offset = body + length
      }
      precondition(entry == entries && read(UInt16.self, index - 16) == 255)
    }
    // The file tells the motion processor's clock, which was some 2.5 s on when
    // the run began; the rows tell the run's, with what came before at its start.
    precondition(!keys.isEmpty && keyTicks.count == keys.count && keyLevels == keys.map(\.a))
    let lead = keyTicks[0] - keys[0].tick
    precondition(lead > 2 * hz && lead <= 5 * hz / 2, "\(lead)")
    func inTheRun(_ tick: UInt64) -> UInt64 { tick > lead ? tick - lead : 0 }
    precondition(keyTicks.map(inTheRun) == keys.map(\.tick))
    let rises = drdy.filter { $0.a == 1 }.map(\.tick)
    precondition(!rises.isEmpty && imu.map(inTheRun) == rises)
    // The samples pause once while the firmware powers up the gyro; from the
    // end of that start-up they come every 10 ms.
    let pauses = zip(imu, imu.dropFirst()).filter { $1 - $0 != hz / 100 }
    precondition(pauses.count <= 1 && pauses.allSatisfy { $0.0 < 2 * hz && $0.1 - $0.0 <= hz * 8 / 100 }, "\(pauses)")
    let step = PhysicsV1.stepTicks
    precondition(samples.count > 3 && samples[0] < step)
    for (i, tick) in samples.enumerated() {
      let firstStepAtOrAfter = (UInt64(i) * (hz / 60) + step - 1) / step
      precondition(tick == samples[0] + firstStepAtOrAfter * step)
    }
    precondition(samples.last! + hz / 60 + step >= imu.last!)
    print("TELEMETRY_OK \(samples.count) frames at 60 Hz, \(imu.count) IMU samples at 100 Hz, \(keyTicks.count) key transitions")
  }

  /// Boot the OEM image inside this process, through the path the app uses.
  @MainActor static func checkBoard(
    frameworks: URL, root: String, firmware: String, scene: URL, recordings: URL
  ) async throws {
    let board = SessionRequest(
      kind: .board, robot: "roborock_s50", scene: scene,
      slots: [
        "ap": .bootDirectory(URL(fileURLWithPath: root, isDirectory: true), kernel: nil),
        "mcu": .vendorImage(URL(fileURLWithPath: firmware)),
      ],
      unicornLibrary: frameworks.appendingPathComponent("libunicorn.2.dylib"),
      shimDirectory: frameworks, seconds: 6)
    // The window of an app built with these images: it asks for the robot's map.
    let run = RobotRun(bundled: BundledImages(firmware: firmware, linuxRoot: root, frameworks: frameworks))
    precondition(run.hasLinux)
    // The robot's own MCU reports its pins from the reset on.
    run.traceMCU = true
    run.launch(
      board, library: frameworks.appendingPathComponent("libsweepersim_engine.dylib"),
      recordings: recordings)
    precondition(run.running, run.log.joined(separator: "\n"))
    func virtual() -> Double { run.virtualSeconds ?? 0 }
    try await until(within: 600) { !run.running || virtual() >= 1 }
    run.togglePause()
    precondition(run.paused)
    // Output already in flight may still arrive: the clock stands once two
    // looks, a quarter of a second apart, find it where it was.
    var frozen = -1.0
    var looked = ProcessInfo.processInfo.systemUptime
    try await until(within: 60) {
      let now = ProcessInfo.processInfo.systemUptime
      guard now - looked >= 0.25 else { return false }
      defer { (frozen, looked) = (virtual(), now) }
      return virtual() == frozen
    }
    precondition(run.running)
    run.sendRobotKey("A")
    run.sendUART0("echo native")
    run.togglePause()
    try await until(within: 600) { !run.running }
    let recorded = run.rawOutputURL!
    let telemetry = recorded.deletingPathExtension().appendingPathExtension("tlm")
    defer {
      try? FileManager.default.removeItem(at: recorded)
      try? FileManager.default.removeItem(at: telemetry)
    }
    let text = String(decoding: try Data(contentsOf: recorded), as: UTF8.self)
    precondition(run.phase == L.phaseFinished, run.phase + "\n" + String(text.suffix(600)))
    let expected = [
      "Linux version 3.4.39", #""type":"state","state":"paused""#, "CONTROL_KEY key=A ack=true",
      "CONTROL_UART0 queued=12", "UART2 AP_TX=", "CLOCK {",
    ]
    let missing = expected.filter { !text.contains($0) }
    precondition(missing.isEmpty, "\(missing)")
    // Nothing advanced while it was paused: it went on where it had paused.
    let states = try text.split(separator: "\n").filter { $0.contains(#""type":"state""#) }.map {
      try JSONSerialization.jsonObject(with: Data($0.utf8)) as! [String: Any]
    }
    func time(_ line: [String: Any]) -> UInt64 { (line["t_ns"] as! NSNumber).uint64Value }
    let pause = states.firstIndex { $0["state"] as? String == "paused" && time($0) > 0 }!
    precondition(
      states[pause + 1]["state"] as? String == "running" && time(states[pause]) == time(states[pause + 1]),
      "\(states[pause]) then \(states[pause + 1])")
    // Nothing has started the scanner's motor this early, so it measures nothing.
    precondition(virtual() >= 6 && run.livePose != nil)
    precondition(run.scanner == .stopped && run.scanBeams.isEmpty)
    precondition(!run.mcuLog.isEmpty && run.liveLedPwmPct != nil)
    let traced = run.mcuRecording
    // Traced for the analyzer, recorded as a run that is not.
    let asked = [#""type":"tracing""#, #""type":"channel""#, "MCU_EVENTS", "LINUX_EVENTS", "PANEL_HIGH_PCT"]
    precondition(asked.filter(text.contains).isEmpty && run.mcuTransfers == traced.total)
    for channel in [Channel.console, .tx, .rx, .spi, .drdy] {
      let list = traced.channels[channel] ?? []
      precondition(!list.isEmpty, channel.title)
      precondition(zip(list, list.dropFirst()).allSatisfy { $0.tick <= $1.tick }, channel.title)
    }
    try checkTelemetry(telemetry, drdy: traced.channels[.drdy]!, keys: traced.channels[.keys] ?? [])
    // The console channel carries the text of the MCU log lines.
    let spoken = Set(run.mcuLog.map { $0.trimmingCharacters(in: .whitespaces) })
    let wire = String(decoding: traced.channels[.console]!.map(\.a), as: UTF8.self)
    let first = wire.split(whereSeparator: \.isNewline).first?.trimmingCharacters(in: .whitespaces) ?? ""
    precondition(spoken.contains(first), first + " / " + (run.mcuLog.first ?? ""))
    precondition(traced.all.first!.tick < 72_000 && traced.all.last!.tick > 5 * 72_000_000)
    let bounded = Recording(api: traced.api)
    bounded.limit = 1000
    bounded.append(rows: rows((0..<2500).map { [UInt64($0), UInt64($0 % 2 == 0 ? 2 : 4), 1, 2] }))
    precondition(bounded.total == 2500 && bounded.all.count <= 1000 && bounded.all.last?.tick == 2499)
    precondition(bounded.count(.tx) + bounded.count(.spi) == bounded.all.count)
    precondition(bounded.all.first?.id == 2500 - bounded.all.count)
    // The app asks for the robot's map before the first tick; six seconds
    // is before the robot's application has mapped anything.
        precondition(run.robotMap.status != nil && run.robotMap.grid == nil, "\(String(describing: run.robotMap.status))")
    print("ROBOT_MAP_BOARD_OK status \(run.robotMap.status!) at \(run.robotMap.time ?? 0) s")
    print(
      "MCU_TRACE_OK \(traced.total) transfers from tick \(traced.all.first!.tick): "
        + [Channel.console, .tx, .rx, .spi, .drdy].map { "\($0.title) \(traced.count($0))" }
        .joined(separator: ", "))
    print(
      "NATIVE_BOARD_OK \(virtual()) s in process, pause held at \(frozen) s, "
        + "\(run.mcuLog.count) MCU lines, \(text.utf8.count) B recorded")
  }

  @MainActor static func checkProcessorSelection(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("profile \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    // Exercise both public S50 execution modes in independent sessions.
    guard let dir = ProcessInfo.processInfo.environment["SWEEPERSIM_NODE_EXAMPLE_DIR"] else { return }
    let libraries = URL(fileURLWithPath: dir)
    let edge = String(repeating: "#", count: 40)
    let inside = "#" + String(repeating: ".", count: 38) + "#"
    let scene = scratch.appendingPathComponent("room")
    try Data(("lidar 40 40 0.1 2 2 0 " + edge + String(repeating: inside, count: 38) + edge).utf8).write(to: scene)
    let desktop = scratch.appendingPathComponent("gui/SwiftUI")
    try fm.createDirectory(at: desktop, withIntermediateDirectories: true)
    try Data().write(to: desktop.appendingPathComponent("LinuxPanel.swift"))
    let bundled = BundledImages(firmware: nil, linuxRoot: nil, frameworks: libraries)
    for board in [false, true] {
      let run = RobotRun(bundled: bundled)
      precondition(run.physics.latest == nil && run.scanBeams.isEmpty)
      var setup = SessionSetup(robot: .resolve("roborock_s50"), bundled: bundled)
      if board { setup.wholeRobot = false }
      setup.libraryBoard = board
      run.apply(setup)
      let profile = run.robot
      var job = try run.setup.request(scene: scene, bundled: bundled)
      precondition(job.kind == (board ? .board : .firmware) && job.slots.keys.sorted() == ["ap", "mcu"])
      job.seconds = board ? 0.7 : 0.6
      run.launch(job, library: runtime, recordings: scratch.appendingPathComponent("recordings"))
      precondition(run.running, run.failure ?? run.phase)
      precondition(run.robot == profile)
      // A running session keeps its own choices.
      var other = setup
      other.libraryBoard.toggle()
      run.apply(other)
      precondition(run.setup == setup)
      if !board { run.sendRobotKey("A") }
      try await until(within: 120) { !run.running }
      precondition(run.failure == nil && run.phase == L.phaseFinished, run.failure ?? run.phase)
      if !board {
        let upper = 359
        precondition(run.scanBeams.count == upper + 1 && run.scanBeams.last?.bin == upper)
        let missing = run.scanBeams.filter { $0.distance == 0 }
        precondition(missing.allSatisfy { $0.x == $0.ox && $0.y == $0.oy })
        precondition(run.scanBeams.allSatisfy { $0.distance == 0 || $0.distance > 1 })
        precondition(missing.map(\.bin) == Array(99...105) + Array(223...230) + Array(350...355))
        print("LIDAR_COVER_OK", profile.value, missing.count, run.scanBeams.count)
      } else {
        precondition(run.log.contains { $0.contains("UART2 AP_TX=28 MCU_TX=7") })
      }
      print("PROFILE_DEMO_OK", profile.value, board ? "board" : "firmware", run.scanBeams.count)
    }
    // Every robot of the list drives on the example.
    for robot in RobotChoice.all {
      let run = RobotRun(bundled: bundled)
      run.apply(SessionSetup(robot: robot, bundled: bundled))
      var job = try run.setup.request(scene: scene, bundled: bundled)
      precondition(job.kind == .firmware)
      job.seconds = 3
      run.launch(job, library: runtime, recordings: scratch.appendingPathComponent("recordings"))
      run.sendRobotKey("A")
      try await until(within: 120) { !run.running }
      precondition(run.failure == nil && run.phase == L.phaseFinished, run.failure ?? run.phase)
      let moved = run.livePose.map { hypot($0.x - 2, $0.y - 2) } ?? 0
      let hits = run.scanBeams.filter { $0.distance > 0 }.count
      print(String(
        format: "ROBOT_DEMO %@ moved %.3f m, rays %d, beams %d, hits %d, scanner %@", robot.value, moved,
        run.scanBeams.count, hits, String(describing: run.scanner)))
      precondition(moved > 0.05, "\(robot.value) does not drive")
    }
  }

  /// A run that does not open or does not load leaves no recording.
  @MainActor static func checkRecordedFailures(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("failures \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let empty = scratch.appendingPathComponent("library")
    try Data("x".utf8).write(to: empty)
    let room = URL(fileURLWithPath: "scenes/room.json").standardizedFileURL
    for (name, scene) in [("open", scratch.appendingPathComponent("no house")), ("load", room)] {
      let recordings = scratch.appendingPathComponent(name)
      let run = RobotRun()
      run.launch(
        SessionRequest(
          kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(empty)]),
        library: runtime, recordings: recordings)
      try await until { !run.running }
      precondition(run.phase == L.phaseError && run.failure != nil, run.phase)
      let files = (try? fm.contentsOfDirectory(at: recordings, includingPropertiesForKeys: nil)) ?? []
      precondition(files.isEmpty && run.rawOutputURL == nil, "\(name): a run that did not start left \(files)")
    }
    print("RECORDED_FAILURES_OK")
  }

  /// A quit is answered once the run's files are whole, during the load and
  /// while it runs.
  @MainActor static func checkFilesClosedAtQuit(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("quit \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let scene = URL(fileURLWithPath: "scenes/room.json").standardizedFileURL
    let library = runtime.deletingLastPathComponent().appendingPathComponent("libminimal_universal.dylib")
    for (name, seconds) in [("loading", 0.0), ("running", 0.5)] {
      let recordings = scratch.appendingPathComponent(name)
      let run = RobotRun()
      run.launch(
        SessionRequest(kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(library)]),
        library: runtime, recordings: recordings)
      if seconds > 0 { try await until { (run.virtualSeconds ?? 0) >= seconds } }
      var answers = [(summed: Bool, indexed: Bool)]()
      run.shutDown(within: 20) {
        let files = (try? fm.contentsOfDirectory(at: recordings, includingPropertiesForKeys: nil)) ?? []
        func bytes(_ kind: String) -> Data {
          files.first { $0.pathExtension == kind }.flatMap { try? Data(contentsOf: $0) } ?? Data()
        }
        let last = String(decoding: bytes("jsonl"), as: UTF8.self).split(separator: "\n").last ?? ""
        answers.append((last.contains("\"exit_code\""), bytes("tlm").suffix(8).elementsEqual("RSimIDX1".utf8)))
      }
      try await until { !answers.isEmpty && !run.running }
      precondition(answers.count == 1 && answers[0].summed && answers[0].indexed, "\(name): \(answers)")
    }
    print("QUIT_OK the recording is whole when the quit is answered, loading and running")
  }

  /// Lost physics samples are counted apart from the other rows that were
  /// lost: the engine's own loss mark, and what a long run no longer keeps.
  @MainActor static func checkLostRows(runtime: URL) async throws {
    var mark = sweepersim_mark_v1()
    mark.kind = UInt32(SWEEPERSIM_MARK_LOSS)
    mark.value = 5
    var translation = RunTranslation(run: 1)
    var told = RunUpdate()
    translation.take(marks: [mark], &told)
    precondition(told.eventsLost == 5 && told.samplesLost == 0, "\(told.eventsLost) events, \(told.samplesLost) samples")

    let scene = URL(fileURLWithPath: "scenes/room.json").standardizedFileURL
    let library = runtime.deletingLastPathComponent().appendingPathComponent("libminimal_universal.dylib")
    let request = SessionRequest(
      kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(library)], seconds: 60)
    let session = try EngineSession(NativeRuntime.open(library: runtime), configuration: request.configuration(pace: 0, record: nil))
    try session.command(.start)
    try session.command(.resume)
    try await until(within: 120) { (try? session.command(.info).ns) ?? 0 >= 60_000_000_000 }
    var update = RunUpdate()
    try translation.collect(session, into: Snapshots(), &update)
    let steps = Int(update.physics.last!.sequence)
    precondition(
      update.samplesLost > 0 && update.samplesLost == steps - update.physics.count,
      "\(update.samplesLost) samples lost of \(steps), \(update.physics.count) here, \(update.eventsLost) events")
    let run = RobotRun()
    run.physics.attach(library: runtime)
    run.apply(update)
    run.apply(told)
    precondition(
      run.physics.dropped == UInt64(update.samplesLost) && run.physics.eventsLost == UInt64(update.eventsLost + 5))
    print("LOST_ROWS_OK \(update.samplesLost) samples and \(update.eventsLost + 5) events, apart")
  }

  /// The consoles from their rows: the MCU alone tells its terminal byte by
  /// byte, a prompt included; the others tell lines.
  @MainActor static func checkConsoleRows() {
    func name(_ text: String) -> sweepersim_name_v1 {
      var row = sweepersim_name_v1()
      row.list = UInt32(SWEEPERSIM_CHANNEL_NAMES)
      withUnsafeMutableBytes(of: &row.name) { $0.copyBytes(from: Array(text.utf8)) }
      return row
    }
    func pins(_ text: String) -> [sweepersim_pin_v1] {
      text.utf8.map {
        var row = sweepersim_pin_v1()
        row.value = UInt32($0)
        return row
      }
    }
    func line(_ text: String, ends: Bool) -> sweepersim_console_v1 {
      var row = sweepersim_console_v1()
      row.length = UInt16(text.utf8.count)
      row.ends = ends ? 1 : 0
      withUnsafeMutableBytes(of: &row.bytes) { $0.copyBytes(from: Array(text.utf8)) }
      return row
    }
    let run = RobotRun()
    var alone = RunTranslation(run: 1, byteTerminal: true)
    alone.take(names: [name("mcu.usart1.tx")][...])
    func tell(_ text: String) {
      var update = RunUpdate()
      alone.take(pins: pins(text), lost: 0, &update)
      // Its console rows say the same lines a second time.
      alone.take(console: [line(String(text.prefix(16)), ends: true)], &update)
      run.apply(update)
    }
    tell("ab\r\nmsh >")
    precondition(run.mcuLog == ["ab", "msh >"] && run.mcuLogRevision == 2, "\(run.mcuLog)")
    run.apply(RunUpdate())
    precondition(run.mcuLog == ["ab", "msh >"])
    tell("x")
    precondition(run.mcuLog == ["ab", "msh >x"] && run.mcuLogRevision == 2, "\(run.mcuLog)")
    tell("\nmsh >")
    precondition(run.mcuLog == ["ab", "msh >x", "msh >"] && run.mcuLogRevision == 3, "\(run.mcuLog)")
    // A line is taken as ended at 4096 bytes, the waiting prompt's included.
    tell(String(repeating: "y", count: 4096) + "\n")
    precondition(run.mcuLog.count == 4 && run.mcuLog[2].utf8.count == 4096 && run.mcuLog[3] == "yyyyy", "\(run.mcuLog.count)")

    var board = RunTranslation(run: 2)
    board.take(names: [name("mcu.usart1.tx")][...])
    let boardRun = RobotRun()
    var update = RunUpdate()
    board.take(console: [line("ab", ends: false), line("cd\r\n", ends: true), line("ef", ends: false)], &update)
    boardRun.apply(update)
    precondition(boardRun.mcuLog == ["abcd"], "\(boardRun.mcuLog)")
    // A transfer is listed at the run's time, not at its processor's tick.
    var pin = sweepersim_pin_v1()
    (pin.tick, pin.ns) = (180_036_000, 1_000_000)
    var transfers = RunUpdate()
    board.take(pins: [pin], lost: 0, &transfers)
    precondition(transfers.transfers.map(\.tick) == [72_000], "\(transfers.transfers)")
    print("CONSOLE_ROWS_OK lines from rows, the MCU alone's waiting one included")
  }

  /// A run of the app and the same run on the command line record the same
  /// lines; only the summary's times differ.
  @MainActor static func checkRecordingEqualsCommandLine(runtime: URL, command: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("recording \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let scene = URL(fileURLWithPath: "scenes/room.json").standardizedFileURL
    let library = runtime.deletingLastPathComponent().appendingPathComponent("libminimal_universal.dylib")
    let theirs = scratch.appendingPathComponent("command-line.jsonl")
    let process = Process()
    process.executableURL = command
    process.arguments = [
      "run", "--robot", "roborock_s50", "--for", "2s", "--pace", "1", "--scene", scene.path,
      "--processor", "all=library:\(library.path)", "--output", theirs.path,
    ]
    process.standardOutput = FileHandle.nullDevice
    process.standardError = FileHandle.nullDevice
    try process.run()
    try await until { !process.isRunning }
    precondition(process.terminationStatus == 0, "the command line failed")
    let run = RobotRun()
    run.launch(
      SessionRequest(
        kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(library)], seconds: 2),
      library: runtime, recordings: scratch.appendingPathComponent("app"))
    try await until { !run.running }
    precondition(run.phase == L.phaseFinished && run.failure == nil, run.failure ?? run.phase)
    let ours = run.rawOutputURL!
    let (app, line) = try (
      String(contentsOf: ours, encoding: .utf8).split(separator: "\n"),
      String(contentsOf: theirs, encoding: .utf8).split(separator: "\n"))
    precondition(line.count > 10 && app.count == line.count, "\(app.count) lines against \(line.count)")
    for i in 1..<line.count - 1 { precondition(app[i] == line[i], "line \(i): \(app[i]) | \(line[i])") }
    for key in ["state", "virtual_s", "events_written", "events_skipped", "exit_code", "exit"] {
      func value(_ text: Substring) throws -> String {
        let object = try JSONSerialization.jsonObject(with: Data(text.utf8)) as? [String: Any]
        return String(describing: object?[key] ?? "-")
      }
      let (a, b) = try (value(app[app.count - 1]), value(line[line.count - 1]))
      precondition(a == b, "\(key): \(a) | \(b)")
    }
    print("RECORDING_OK \(app.count) lines equal the command line's")
  }

  // MARK: The MCU bench

  @MainActor static func benchIdle(_ run: RobotRun) async throws {
    // Loading, a step or a run in flight; a failed bench is not running.
    try await until { !run.running || (run.bench != nil && !run.benchBusy) }
  }

  @MainActor static func until(within: Double = 30, line: UInt = #line, _ condition: () -> Bool) async throws {
    let start = ProcessInfo.processInfo.systemUptime
    while !condition() {
      precondition(ProcessInfo.processInfo.systemUptime - start < within, "timed out, line \(line)")
      try await Task.sleep(nanoseconds: 5_000_000)
    }
  }

  /// Start the bench on `image` in the MCU's place, in `scene`.
  @MainActor static func launchBench(
    _ run: RobotRun, image: URL, scene: URL, library: URL
  ) {
    run.launch(
      SessionRequest(
        kind: .bench, robot: "roborock_s50", scene: scene, slots: ["mcu": .vendorImage(image)]),
      library: library,
      recordings: FileManager.default.temporaryDirectory.appendingPathComponent("bench recordings"))
  }

  /// Whether the MCU holds this drive as asked, to the precision it keeps.
  static func commanded(_ state: BenchState?, _ speed: Double, _ turn: Double) -> Bool {
    state.map { abs($0.command[0] - speed) < 1e-6 && abs($0.command[1] - turn) < 1e-6 } ?? false
  }

  /// The bench as the window drives it, on a few bytes of Thumb written here:
  /// vectors, `adds r0, #1` and a branch back.
  @MainActor static func checkBench(runtime: URL) async throws {
    var image = Data()
    for word: UInt32 in [0x2001_0000, 0x0800_0009] {
      withUnsafeBytes(of: word.littleEndian) { image.append(contentsOf: $0) }
    }
    image.append(contentsOf: [0x01, 0x30, 0xfd, 0xe7])
    let house = URL(fileURLWithPath: "scenes/default/house.json").standardizedFileURL
    let scratch = FileManager.default.temporaryDirectory.appendingPathComponent("bench \(UUID().uuidString)")
    try FileManager.default.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? FileManager.default.removeItem(at: scratch) }
    let flash = scratch.appendingPathComponent("flash.bin")
    try image.write(to: flash)

    var setup = SessionSetup(robot: .resolve("roborock_s50"), bundled: BundledImages(bundle: .main))
    setup.choose(ap: .none)
    let run = RobotRun()
    run.apply(setup)
    precondition(run.isBench && run.hasBoard && !run.hasLinux)
    launchBench(run, image: flash, scene: house, library: runtime)
    try await benchIdle(run)
    // The bench keeps no recording of its states: they have no end.
    precondition(run.rawOutputURL == nil, "the bench records")
    precondition(run.running && run.paused && run.failure == nil, run.failure ?? "bench")
    // MCU Focus may open at any time: a paused bench has its registers.
    precondition(run.bench!.ticks == 0 && run.bench!.register("pc") == 0x0800_0008, "\(run.bench!.ticks) \(run.bench!.registers)")
    precondition(run.bench!.register("sp") == 0x2001_0000 && run.benchCanPlace)
    precondition(run.scanBeams.count == 360 && run.livePose != nil)
    // The house's own start.
    let start = [run.livePose!.x, run.livePose!.y]

    run.stepBench(1)
    try await benchIdle(run)
    precondition(run.bench!.ticks == 1 && run.bench!.register("pc") == 0x0800_000a && run.bench!.register("r0") == 1)
    run.stepBench(72_000)
    try await benchIdle(run)
    precondition(run.bench!.ticks == 72_001 && run.paused)

    run.benchSpeed = 4
    run.togglePause()
    precondition(!run.paused && run.phase == L.phaseRunning)
    try await until { (run.bench?.ticks ?? 0) > 20_000_000 }
    run.togglePause()
    precondition(run.paused && run.phase == L.phasePaused)
    try await benchIdle(run)
    // One step from a paused bench is one tick: nothing ran in between.
    let paused = run.bench!.ticks
    run.stepBench(1)
    try await benchIdle(run)
    let frozen = run.bench!.ticks
    precondition(frozen == paused + 1, "\(paused) then \(frozen)")

    // A drive command starts a paused bench; the brake does not.
    run.driveBench(0.18, 0)
    try await until { (run.bench?.ticks ?? 0) > frozen + 10_000_000 }
    precondition(commanded(run.bench, 0.18, 0))
    run.togglePause()
    try await benchIdle(run)
    run.driveBench(0, 0)
    try await until { commanded(run.bench, 0, 0) }
    precondition(run.paused)
    // No live sample from a standalone bench: the inspector reads its reply.
    let readings = RobotReadings(
      running: true, sample: nil, pose: run.livePose, scanner: run.scanner,
      rays: run.scanBeams.count, bench: run.bench)
    precondition(readings.tiles.allSatisfy { $0.value != nil })
    precondition(readings.bumperContact == 0)

    // A blocked spot is refused with a reason and the bench goes on; the
    // middle of the floor the scene shows is free.
    run.placeBench(at: [start[0] + 0.1, start[1], 0])
    try await until { run.failure != nil }
    precondition(run.running && run.paused && abs(run.livePose!.x - start[0]) < 1e-6)
    run.failure = nil
    let free = try SceneFile.read(from: house, runtime: runtime).start
    run.placeBench(at: free)
    try await until { abs((run.livePose?.x ?? 0) - free[0]) < 1e-3 && abs(run.livePose!.y - free[1]) < 1e-3 }
    precondition(run.failure == nil && run.paused)

    // Nothing answers a version request here, so this run is paused by hand.
    let before = run.bench!.ticks
    run.runBench(until: .reply)
    precondition(run.benchUntil == .reply && !run.paused)
    try await until { run.bench!.ticks > before }
    run.togglePause()
    try await benchIdle(run)
    precondition(run.benchUntil == nil && run.paused)

    let events = run.mcuRecording.all
    let transfers = try run.mcuRecording.api!.transfersCSV(events)
    precondition(transfers.split(separator: "\n").count == events.count + 1)
    let scanRows = try run.mcuRecording.scan.csv().split(separator: "\n").count
    precondition(scanRows > 1)

    run.resetBench()
    try await benchIdle(run)
    precondition(run.running && run.paused && run.bench!.ticks == 0)
    precondition(abs(run.livePose!.x - start[0]) < 1e-8)
    run.stop()
    precondition(!run.running && run.phase == L.phaseStopped && run.bench != nil)
    run.resetBench()
    try await benchIdle(run)
    precondition(run.running && run.bench!.ticks == 0)
    run.stop()

    // A flash image that is none.
    try Data().write(to: flash)
    launchBench(run, image: flash, scene: house, library: runtime)
    try await benchIdle(run)
    precondition(!run.running && run.phase == L.phaseError && run.failure != nil)
    print(
      "BENCH_OK synthetic image: step, run, pause, drive, brake, place, reset, stop, "
        + "\(events.count) transfers, \(scanRows - 1) scan rows, inspector readings")
  }

  /// The same, on the vendor's firmware from your own dump.
  @MainActor static func checkBenchFirmware(runtime: URL, image file: URL, house: URL) async throws {
    let sceneFile = try SceneFile.read(from: house, runtime: runtime)
    var setup = SessionSetup(robot: .resolve("roborock_s50"), bundled: BundledImages(bundle: .main))
    setup.choose(ap: .none)
    let run = RobotRun()
    run.apply(setup)
    func start(at pose: [Double]? = nil) async throws {
      run.stop()
      launchBench(run, image: file, scene: house, library: runtime)
      try await benchIdle(run)
      guard let pose else { return }
      run.placeBench(at: pose)
      try await until { abs((run.livePose?.x ?? .infinity) - pose[0]) < 1e-3 }
    }
    func step(_ ticks: UInt64) async throws {
      run.stepBench(ticks)
      try await benchIdle(run)
    }
    func goal(_ goal: BenchGoal) async throws {
      run.runBench(until: goal)
      try await benchIdle(run)
    }
    func drive(_ speed: Double, _ turn: Double) async throws {
      run.driveBench(speed, turn, resume: false)
      try await until { commanded(run.bench, speed, turn) }
    }
    var state: BenchState { run.bench! }

    try await start()
    precondition(run.paused && state.ticks == 0 && state.register("pc") == 0x0800_3954)
    try await step(1)
    precondition(state.ticks == 1 && state.register("pc") == 0x0800_3956)
    try await step(72_000)
    precondition(state.ticks == 72_001)
    print("RESET_STEP_OK PC 0x08003954 -> 0x08003956, +1 tick, +72000 ticks")
    try await start()
    try await goal(.reply)
    precondition(run.paused && state.version && state.ready)
    precondition(state.register("vtor") == 0x0800_8800 && state.hclk == 72_000_000)
    precondition(run.mcuLog.contains { $0.contains("Full RAM Test OK") })
    let registers = portRegisters.map { state.register($0) }
    precondition(registers.allSatisfy { $0 != nil })
    precondition([2, 7, 11].allSatisfy { registers[$0] != 0 })
    print("INSPECTOR_OK 23 core registers, VTOR, 13 serial registers")
    let request: [UInt8] = [0xaa, 0x02, 0x01, 0x80, 0x00, 0x2f]
    // The stand-in repeats its four requests until the firmware listens.
    let burst = Array(repeating: request, count: 4).flatMap { $0 }
    let asked = run.mcuRecording.channels[.rx]?.map(\.a) ?? []
    precondition(!asked.isEmpty && asked == Array(repeating: burst, count: asked.count / burst.count).flatMap { $0 })
    precondition(run.mcuRecording.count(.tx) > 0 && state.replies > 0)
    let before = state.replies
    print("OEM_UART_OK \(run.mcuRecording.count(.rx)) B RX, \(run.mcuRecording.count(.tx)) B TX, replies=\(before)")
    try await goal(.reply)
    precondition(state.replies > before && run.mcuRecording.count(.rx) == asked.count + burst.count)
    let previousData = state.dataBytes
    try await goal(.imu)
    precondition(state.dataBytes > previousData)
    precondition(run.mcuRecording.channels[.spi]!.contains { $0.b == 0xd1 })
    precondition(run.mcuRecording.count(.drdy) > 0)
    print("OEM_SPI_OK \(run.mcuRecording.count(.spi)) MOSI/MISO pairs, \(state.dataBytes) B IMU")
    let events = run.mcuRecording.all
    precondition(zip(events, events.dropFirst()).allSatisfy { $0.tick <= $1.tick })
    let transferCSV = try run.mcuRecording.api!.transfersCSV(events)
    precondition(transferCSV.split(separator: "\n").count == events.count + 1)

    try await start()
    precondition(run.running && state.ticks == 0)
    print("RESTART_OK")

    // Turned about: at its start the robot faces its dock.
    try await start(at: [sceneFile.start[0], sceneFile.start[1], sceneFile.start[2] + .pi])
    try await drive(0.18, 0)
    try await step(72_000_000 * 5)
    let straight = state
    precondition(straight.wheels.allSatisfy { $0 > 0 } && straight.pulses.allSatisfy { $0 > 0 })
    precondition(run.mcuRecording.count(.left) > 0 && run.mcuRecording.count(.right) > 0)
    try await drive(0, 0.7)
    try await step(2 * 72_000_000)
    precondition(state.wheels[0] < 0 && state.wheels[1] > 0, "\(state.wheels)")
    precondition(state.gyro[2] > 0)
    try await drive(0, 0)
    try await step(72_000_000)
    precondition(state.row.reports > 0 && state.wheels.allSatisfy { abs($0) < 0.001 })
    print("MOTION_OK TLV7=\(state.row.reports), pulses=\(state.pulses), stop")

    try await start()
    var history: ScanHistory { run.mcuRecording.scan }
    precondition(history.beams.count == 360)
    let shown = try history.csv()
    precondition(shown.contains("\npreview,"))
    try await step(40_000)
    try await step(14_400_000)
    precondition(history.beams.count == 360)
    let swept = try history.csv()
    precondition(!swept.contains("\npreview,"))
    print("LIDAR_OK preview then \(history.beams.count) samples, hits=\(history.hits)")

    run.benchSpeed = 0
    for (name, probe) in [("wall", sceneFile.wall), ("stairs", sceneFile.stairs)] {
      guard let at = probe else {
        print("SENSOR_SKIPPED \(name): the scene has no such pose")
        continue
      }
      try await start(at: at)
      run.driveBench(0.18, 0)
      try await until { !run.running || (run.bench?.ticks ?? 0) >= 432_000_000 }
      run.togglePause()
      try await benchIdle(run)
      precondition(commanded(run.bench, 0.18, 0) && run.paused)
      // What the firmware told Linux, its log included.
      let linked = String(decoding: (run.mcuRecording.channels[.tx] ?? []).map(\.a), as: UTF8.self)
      if name == "wall" {
        precondition(state.bumper == 3 && state.cliff == 0 && state.reportedBumper == [1, 1])
        precondition(linked.contains("Bumper On"))
      } else {
        precondition(state.bumper == 0 && state.cliff == 3 && state.reportedCliff == [0, 17])
        precondition(state.duty == [0, 0] && linked.contains("NEED BRAKE"))
      }
      print("SENSOR_OK \(name) PD8/10=\(state.bumper) missing=\(state.cliff) PWM=\(state.duty)")
    }
    run.stop()
  }

  @MainActor static func main() async throws {
    signal(SIGPIPE, SIG_IGN)
    let viewLibrary = CommandLine.arguments.dropFirst().first.map { URL(fileURLWithPath: $0) }
    RobotCatalog.library = viewLibrary
    if let viewLibrary {
      guard let trace = TraceLibrary.load(viewLibrary) else { throw CocoaError(.executableLink) }
      checkRobotLive(api: trace)
      try checkRobotLiveFormatting(api: trace, runtime: viewLibrary)
      try checkDrawnSensors(runtime: viewLibrary)
      try await checkEditedRobot(runtime: viewLibrary)
      try checkFrontWordIsClear(runtime: viewLibrary)
      checkConsolesAndScanner(api: trace)
      checkQuietRun(api: trace)
      try checkRobotsReadOnce()
      try checkPinChannels(api: trace)
      try checkTraceRetention(api: trace)
      try checkBrushes(api: trace, runtime: viewLibrary)
      try checkRobotOverFloor(runtime: viewLibrary)
      checkTrailShape()
    }
    await checkCSVWrite()
    checkRobotMap()
    checkSceneCamera()
    checkMapLayer()
    checkRooms()
    checkTraceDemand()
    checkMiddleMap()
    try checkReferenceScan(runtime: viewLibrary)
    if let viewLibrary { try await checkComparisonScan(runtime: viewLibrary) }
    try checkFollowFrames()
    try checkLidarDepth()
    try checkSmoothing()
    checkPhysicsPanel()
    if let viewLibrary {
      try checkMechanics(runtime: viewLibrary)
      try checkRobotNobodyNamed(runtime: viewLibrary)
      try checkBrokenMesh(runtime: viewLibrary)
    }
    checkMapContrast()
    let args = CommandLine.arguments
    if args.count >= 2 { checkSharedView(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkPhysicsHistory(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkSoftSkin(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try await checkScenes(runtime: URL(fileURLWithPath: args[1])) }
    try checkSessionSetup()
    if let viewLibrary { try checkEveryChoiceOpens(runtime: viewLibrary) }
    if let viewLibrary { try await checkProcessorSelection(runtime: viewLibrary) }
    if let viewLibrary { try await checkRecordedFailures(runtime: viewLibrary) }
    checkConsoleRows()
    if let viewLibrary { try await checkLostRows(runtime: viewLibrary) }
    if let viewLibrary { try await checkFilesClosedAtQuit(runtime: viewLibrary) }
    if let viewLibrary, let command = ProcessInfo.processInfo.environment["SWEEPERSIM_CLI"] {
      try await checkRecordingEqualsCommandLine(runtime: viewLibrary, command: URL(fileURLWithPath: command))
    }
    if let viewLibrary { try await checkBench(runtime: viewLibrary) }
    // With the runtime library alone, only the checks that need no firmware.
    guard args.count >= 3 else {
      print("SKIPPED the board and MCU firmware checks: SWEEPERSIM_FIRMWARE is not set")
      if let viewLibrary { try await checkHungLibrary(runtime: viewLibrary) }
      return
    }
    if args.count == 7 {
      try await checkBoard(
        frameworks: URL(fileURLWithPath: args[3]), root: args[4], firmware: args[2],
        scene: URL(fileURLWithPath: args[5]), recordings: URL(fileURLWithPath: args[6]))
    }
    try await checkBenchFirmware(
      runtime: URL(fileURLWithPath: args[1]), image: URL(fileURLWithPath: args[2]),
      house: URL(fileURLWithPath: ProcessInfo.processInfo.environment["SWEEPERSIM_SCENE"]!))
    // Last: the system's loader is held from here on.
    if let viewLibrary { try await checkHungLibrary(runtime: viewLibrary) }
  }

  /// A firmware library that never returns from its constructor is named, and no
  /// run starts after it. It ends the checks: the process leaves as the app does.
  @MainActor static func checkHungLibrary(runtime: URL) async throws {
    let temp = FileManager.default.temporaryDirectory.appendingPathComponent("hung-\(getpid())")
    try FileManager.default.createDirectory(at: temp, withIntermediateDirectories: true)
    let source = temp.appendingPathComponent("hangs.c")
    try "#include <unistd.h>\n__attribute__((constructor)) static void hang(void) { for (;;) pause(); }\n"
      .write(to: source, atomically: true, encoding: .utf8)
    let library = temp.appendingPathComponent("hangs.dylib")
    let compiler = Process()
    compiler.executableURL = URL(fileURLWithPath: "/usr/bin/cc")
    compiler.arguments = ["-shared", "-o", library.path, source.path]
    try compiler.run()
    compiler.waitUntilExit()
    precondition(compiler.terminationStatus == 0)
    // A chip that halts at once.
    let image = temp.appendingPathComponent("mcu.bin")
    try Data([0, 0, 1, 0x20, 9, 0, 0, 8, 0, 0x20, 0, 0x47]).write(to: image)

    let scene = URL(fileURLWithPath: "scenes/room.json").standardizedFileURL
    let hung = SessionRequest(
      kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(library)], seconds: 1)
    let next = SessionRequest(
      kind: .bench, robot: "roborock_s50", scene: scene, slots: ["mcu": .image(image)], seconds: 0)
    let done = Mutex<String?>(nil)
    Thread.detachNewThread {
      do {
        let first = try EngineSession(NativeRuntime.open(library: runtime), configuration: hung.configuration(pace: 0, record: nil))
        var why = "started"
        do { try first.command(.start) } catch { why = error.localizedDescription }
        try first.command(.stop)
        do {
          _ = try EngineSession(
            NativeRuntime.open(library: runtime), configuration: next.configuration(pace: 0, record: nil))
          why = "the next run was made"
        } catch {
          if error.localizedDescription != why { why = "the next run: \(error.localizedDescription)" }
        }
        done.withLock { $0 = why }
      } catch { done.withLock { $0 = "failed: \(error)" } }
    }
    try await until(within: 90) { done.withLock { $0 } != nil }
    let why = done.withLock { $0 }!
    precondition(why.contains(library.path) && why.contains("still loading"), why)
    print("HUNG_LIBRARY_OK named, and no run starts after it")
    fflush(stdout)
    try FileManager.default.removeItem(at: temp)
    NativeRuntime.leaveIfLibraryStuck(library: runtime)
    preconditionFailure("The checks did not leave")
  }
}
