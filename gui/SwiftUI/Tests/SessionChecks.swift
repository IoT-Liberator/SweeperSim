// SPDX-License-Identifier: Apache-2.0
import AppKit
import Combine
import Foundation
import Observation
import simd

/// Runs the production Swift session against the worker packaged for the GUI.
@main
struct SessionChecks {
  @MainActor static func checkLinuxOutput(api: TraceLibrary) throws {
    var framer = LinuxLineFramer()
    var framed = [String]()
    let split = Data("naïve\r\n\nfinal".utf8)
    for byte in split { framer.push(Data([byte])) { framed.append($0) } }
    framer.finish { framed.append($0) }
    precondition(framed == ["naïve", "", "final"])

    let fm = FileManager.default
    let directory = fm.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try fm.createDirectory(at: directory, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: directory) }
    let source = directory.appendingPathComponent("source")
    let desktop = directory.appendingPathComponent("gui/SwiftUI")
    try fm.createDirectory(at: desktop, withIntermediateDirectories: true)
    try Data().write(to: desktop.appendingPathComponent("LinuxPanel.swift"))
    let rawArchive = try TraceArchive(api: api, recordings: directory.appendingPathComponent("recordings"))
    let archive = rawArchive.url
    precondition(archive.deletingLastPathComponent().path == directory.resolvingSymlinksInPath().appendingPathComponent("recordings").path)
    let count = 100_003
    var raw = Data()
    for i in 0..<count {
      raw.append(contentsOf: "Linux \(i)\r\nSTM32 MCU \(i)\n".utf8)
      raw.append(contentsOf: "POSE x=\(i) y=0 yaw=0 rays=\(i)\n".utf8)
      if i % 10 == 0 {
        raw.append(contentsOf: "CORE virtual=\(Double(i) / 50) wall=\(Double(i) / 100)\n".utf8)
      }
    }
    raw.append(contentsOf: "last liné".utf8)
    try raw.write(to: source)
    let output = LinuxOutput(trace: api)
    // Deliberately starve the UI until the entire stream has been archived.
    output.read(try FileHandle(forReadingFrom: source), archive: rawArchive)
    let batch = output.take()
    let archived = try Data(contentsOf: archive)
    precondition(batch.finished && batch.failure == nil && archived == raw)
    precondition(batch.linux.total == count + 1 && batch.mcu.total == count)
    let linux = ((count - 511)..<count).map { "Linux \($0)" } + ["last liné"]
    let mcu = ((count - 512)..<count).map { "MCU \($0)" }
    precondition(batch.linux.lines == linux && batch.mcu.lines == mcu)
    precondition(batch.core?["wall"] == "1000.0" && batch.speed == 2)
    precondition(batch.trail.count <= LinuxTrail.limit && batch.trail.first == .zero)
    let recent = ((count - 1024)..<count).map { CGPoint(x: CGFloat($0), y: 0) }
    precondition(batch.trail.suffix(1024).elementsEqual(recent))

    let run = LinuxRun()
    run.apply(batch)
    precondition(run.log == linux && run.mcuLog == mcu)
    precondition(run.logRevision == count + 1 && run.mcuLogRevision == count)
    precondition(run.effectiveSpeed == 2 && run.counters["wall"] == "1000.0")
    precondition(run.livePose?.rays == count - 1 && run.poseTrail.suffix(1024).elementsEqual(recent))
    output.consume("next")
    output.consume("STM32 next MCU")
    run.apply(output.take())
    precondition(run.logRevision == count + 2 && run.mcuLogRevision == count + 1)
    precondition(run.log == Array(linux.dropFirst()) + ["next"])
    precondition(run.mcuLog == Array(mcu.dropFirst()) + ["next MCU"])

    // A slow producer reaches the interface as it writes, not once a read
    // buffer has filled or the stream has ended.
    let pipe = Pipe()
    let live = LinuxOutput(trace: api)
    let liveReader = pipe.fileHandleForReading
    let liveArchive = try TraceArchive(api: api, recordings: directory.appendingPathComponent("recordings"))
    DispatchQueue.global().async { live.read(liveReader, archive: liveArchive) }
    try pipe.fileHandleForWriting.write(contentsOf: Data("POSE x=1 y=2 yaw=0 rays=360\nboot\n".utf8))
    var early = live.take()
    for _ in 0..<200 where early.linux.total == 0 {
      Thread.sleep(forTimeInterval: 0.005)
      early = live.take()
    }
    precondition(early.linux.lines == ["boot"] && early.pose?.x == 1 && !early.finished)
    try pipe.fileHandleForWriting.close()
    var late = live.take()
    for _ in 0..<200 where !late.finished {
      Thread.sleep(forTimeInterval: 0.005)
      late = live.take()
    }
    precondition(late.finished && late.failure == nil && late.linux.total == 0)
    print("LINUX_OUTPUT_OK \(count) poses, 512 lines/channel, \(archived.count) raw bytes, live delivery")

    // The scanner follows the board: its speed is shown, and the last sweep
    // leaves the screen when it stops.
    let sweep = "SCAN_RAYS [[1,10,0,0,1,0,1],[2,11,0,0,1,0,1]]"
    let shown = LinuxRun()
    precondition(shown.scanner == nil)
    output.consume("LDS_DATA off t=0.001 rpm=0.0")
    shown.apply(output.take())
    precondition(shown.scanner == .stopped && shown.log == ["LDS_DATA off t=0.001 rpm=0.0"])
    output.consume("LDS_MOTOR on t=1.000 drive=0.990")
    output.consume("LDS_DATA on t=1.100 rpm=60.5")
    output.consume(sweep)
    output.consume("LDS_SPEED t=2.000 rpm=300.02 drive=0.7000 sent=1 skipped=0")
    shown.apply(output.take())
    precondition(shown.scanner == .turning(rpm: 300.02) && shown.scanBeams.count == 2)
    precondition(shown.log.suffix(2) == ["LDS_MOTOR on t=1.000 drive=0.990", "LDS_DATA on t=1.100 rpm=60.5"])
    // A stop and a restart inside one batch keep only what came after the stop.
    output.consume("LDS_DATA off t=3.000 rpm=59.9")
    shown.apply(output.take())
    precondition(shown.scanner == .stopped && shown.scanBeams.isEmpty)
    output.consume(sweep)
    output.consume("LDS_DATA off t=4.000 rpm=59.9")
    output.consume("LDS_DATA on t=5.000 rpm=60.1")
    output.consume("SCAN_RAYS [[3,12,0,0,1,0,1]]")
    shown.apply(output.take())
    precondition(shown.scanner == .turning(rpm: 60.1) && shown.scanBeams.map(\.bin) == [12])
    // A stationary robot still receives newer beams as the scanner wraps.
    let stationary = ScanHistory(api: api)
    stationary.setTrail([.zero])
    let scans = LinuxOutput(trace: api)
    scans.consume("SCAN_RAYS [[10,0,0,0,1,0,1],[369,359,0,0,1,0,1]]")
    stationary.setBeams(scans.take().beams)
    precondition(stationary.last?.bin == 359 && stationary.last?.tick == 369)
    scans.consume("SCAN_RAYS [[370,0,0,0,2,0,2],[10,0,0,0,1,0,1]]")
    stationary.setBeams(scans.take().beams)
    precondition(stationary.trail.count == 1 && stationary.beams.map(\.bin) == [0, 359])
    precondition(stationary.last?.bin == 0 && stationary.last?.tick == 370)
    precondition(stationary.beams[0].distance == 2)
    scans.consume("SCAN_RAYS [[10,0,0,0,1,0,1],[369,359,0,0,1,0,1],[370,0,0,0,2,0,2]]")
    precondition(!scans.take().beamsChanged)
    print("LIDAR_STATIONARY_OK 359 -> 0, newer tick retained")
    print("SCANNER_OK stopped, 300 rpm, sweep cleared on stop")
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

  /// The run hands the window a batch every 50 ms. A view is built again for
  /// what it has read and for nothing else.
  @MainActor static func checkQuietRun(api: TraceLibrary) {
    let run = LinuxRun(trace: api), output = LinuxOutput(trace: api)
    func take(_ line: String) -> LinuxOutput.Batch {
      output.consume(line)
      return output.take()
    }
    let pose = "POSE x=1 y=2 yaw=0 rays=360"
    run.apply(take(pose))
    run.apply(take("SCAN_RAYS [[1,10,0,0,1,0,1]]"))
    func all() {
      _ = (run.phase, run.failure, run.log, run.mcuLog, run.counters, run.effectiveSpeed, run.livePose?.x)
      _ = (run.poseTrail, run.scanBeams, run.scanner, run.robotMap, run.mcuRecording.total, run.traceGaps)
    }
    precondition(!rebuilds(all) { run.apply(LinuxOutput.Batch()) }, "An empty batch rebuilt a view")
    precondition(
      !rebuilds({ _ = run.livePose?.x }) { run.apply(take(pose)) }, "A standing robot rebuilt a view of its pose")
    let sweep = take("SCAN_RAYS [[2,10,0,0,2,0,2]]")
    precondition(rebuilds({ _ = run.scanBeams }) { run.apply(sweep) })
    let next = take("SCAN_RAYS [[3,10,0,0,3,0,3]]")
    precondition(
      !rebuilds({ _ = (run.phase, run.log, run.hasPose, run.scanBeamCount) }) { run.apply(next) },
      "A sweep rebuilt views that do not show it")
    let event = take("MCU_EVENTS [[100,8,1,0]]")
    precondition(rebuilds({ _ = run.mcuRecording }) { run.apply(event) }, "A transfer did not reach its view")
    print("QUIET_RUN_OK a view is built again for what it reads, and for nothing else")
  }

  /// The Linux serial lines and the panel keys, as the analyzer's lanes get
  /// them: synthetic `LINUX_EVENTS` and `MCU_EVENTS` lines through the run's
  /// own reader into its recording. Real traffic is the engine's.
  @MainActor static func checkLinuxEvents(api: TraceLibrary) throws {
    func parseMCUEvents(_ line: String) -> [TraceLibrary.Row]? { api.events(line, kind: 1) }
    func parseLinuxEvents(_ line: String) -> [[UInt64]]? {
      api.events(line, kind: 2)?.map { [$0.tick,$0.channel,$0.a,$0.b] }
    }
    precondition(parseLinuxEvents("MCU_EVENTS [[1,1,2,3]]") == nil)
    precondition(parseMCUEvents("LINUX_EVENTS [[1,10,2,0]]") == nil)
    precondition(
      parseLinuxEvents("LINUX_EVENTS [[700,10,76,0],[790,11,13,0],[3000,12,250,22]]")
        == [[700, 10, 76, 0], [790, 11, 13, 0], [3000, 12, 250, 22]])
    let output = LinuxOutput(trace: api)
    output.consume("MCU_EVENTS [[100,8,1,0],[200,1,65,0],[300,8,0,0]]")
    output.consume("LINUX_EVENTS [[700,10,76,0],[790,11,13,0],[3000,12,250,22],[3100,12,250,200]]")
    output.consume("LINUX_EVENTS [[3200,10,10,0]]")
    let run = LinuxRun(trace: api)
    run.apply(output.take())
    let rec = run.mcuRecording
    precondition(rec.total == 8 && rec.count(.keys) == 2 && rec.count(.console) == 1)
    precondition(rec.count(.uart0Tx) == 2 && rec.count(.uart0Rx) == 1 && rec.count(.scanner) == 2)
    precondition(rec.channels[.scanner]!.map(\.b) == [22, 200] && rec.channels[.scanner]!.allSatisfy { $0.a == 250 })
    precondition(rec.channels[.uart0Tx]!.map(\.a) == [76, 10] && rec.channels[.uart0Rx]!.first?.tick == 790)
    precondition(rec.channels[.keys]!.map(\.a) == [1, 0] && Channel.keys.level && !Channel.scanner.level)
    let csv = try api.transfersCSV(rec.channels[.scanner]!)
    precondition(csv.contains(",LiDAR UART,FA,22\n"))
    // The MCU bench's own recording keeps only what it always did.
    let bench = Recording(api: api)
    bench.append([[1, 10, 65, 0], [2, 8, 1, 0], [3, 1, 66, 0]])
    precondition(bench.all.count == 1 && bench.count(.console) == 1)
    print("LINUX_EVENTS_OK parse, recording of uart0 tx/rx, scanner bursts and keys; bench unchanged")
  }

  @MainActor static func checkBenchView(api: TraceLibrary) throws {
    let history = ScanHistory(api: api)
    let preview = try JSONDecoder().decode([Beam].self, from: Data(
      "[[0,0,0,0,1,0,1],[0,399,0,0,0,0,0]]".utf8))
    let timed = try JSONDecoder().decode([Beam].self, from: Data(
      "[[100,0,0,0,1,0,1],[499,399,0,0,2,0,2],[500,0,0,0,3,0,3]]".utf8))
    func state(_ x: Double, _ rays: [Beam], _ initial: [Beam]? = nil) -> ScanState {
      ScanState(total: 0, hz: 5, bins: 400, range: 8, pose: [x,0,0], rays: rays, preview: initial)
    }
    history.append(state(0, [], preview))
    let frozen = try history.csv()
    precondition(frozen.contains("preview,0,399,") && history.last == nil && history.hits == 1)
    history.append(state(0.001, [timed[0]]))
    precondition(history.beams.count == 1 && history.trail.count == 1)
    history.append(state(0.006, [timed[1],timed[2],timed[0]]))
    precondition(history.beams.count == 2 && history.last?.tick == 500 && history.hits == 2)
    precondition(history.minimum == 2 && history.maximum == 3 && history.trail.count == 2)
    let actual = try history.csv().split(separator: "\n")
    precondition(actual[1].hasPrefix("scan,499,399,") && actual[2].hasPrefix("scan,500,0,"))
    history.append(state(1, [], preview))
    precondition(history.trail.count == 1 && history.trail.first?.x == 1 && history.last == nil)
    let motion = MotionState(command: [], duty: [0.25,0.75], wheels: [-1,2], pose: [0,0,0],
                             imuA: [], imuG: [], pulses: [], received: 0, reports: [])
    let sensors = SensorState(bumper: 0, cliff: 0, mm: [], points: [], tlv: [], changes: [])
    func frame(_ lidar: ScanState?) -> Snapshot {
      Snapshot(sensors: sensors, lidar: lidar, contact: nil, motion: motion,
               ticks: 10, regs: [], peripherals: [], vtor: 0, hclk: 0, ready: true, version: false,
               replies: 0, dataBytes: 0, edges: 0, ledPwmPct: nil, events: [], error: nil)
    }
    precondition(history.drive(frame(nil)) == nil)
    let sample = history.drive(frame(state(1, [])))
    precondition(sample?.duty == 0.5 && sample?.speed == 0.5 && sample?.tick == 10)
    precondition(history.drive(frame(state(1, []))) == nil)
    print("SHARED_BENCH_OK preview, 399 wrap, pose reset, extrema, CSV order and duplicate drive")
  }

  @MainActor static func checkTraceRetention(api: TraceLibrary) throws {
    let tape = Recording(api: api)
    tape.limit = 4
    tape.wide = true
    tape.append((0..<6).map { [100, 2, UInt64($0), 0] })
    precondition(tape.all.map(\.id) == [4,5] && tape.channels[.tx]!.map(\.id) == [4,5])
    tape.append([[100,9,3,0], [100,9,1,0]])
    precondition(tape.channels[.bumper]!.map(\.a) == [3,1] && tape.count(.tx) == 2)
    tape.append([[100,1,65,0], [100,1,13,0], [100,1,10,0], [100,1,66,0], [100,12,249,230]])
    precondition(tape.all.map(\.id) == [11,12] && tape.count(.bumper) == 0 && tape.count(.tx) == 0)
    precondition(tape.consoleLines == ["A"] && tape.partial == "B")
    tape.append([[101,1,67,0], [101,1,10,0]])
    precondition(tape.consoleLines == ["A","BC"] && tape.partial.isEmpty)
    precondition(tape.all.count == tape.channels.values.reduce(0) { $0 + $1.count })
    let last = Recording(api: api)
    last.limit = 1
    last.append([[100,2,1,0], [100,4,0,1]])
    precondition(last.total == 2 && last.all.count == last.channels.values.reduce(0) { $0 + $1.count })
    print("TRACE_RETENTION_OK same-tick 2/2, stable IDs, bumper and console")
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

  /// The scene view's smoothing and its reading of the engine's snapshot,
  /// without a run: the layout of the C struct, snapshot interpolation as the
  /// fallback, and the source's choice between them.
  @MainActor static func checkSmoothing() throws {
    precondition(MemoryLayout<TruthV1>.size == 144 && MemoryLayout<TruthV1>.stride == 144)
    precondition(MemoryLayout<TruthV1>.offset(of: \.sequence) == 16 && MemoryLayout<TruthV1>.offset(of: \.x) == 32)
    precondition(MemoryLayout<TruthV1>.offset(of: \.scannerX) == 80 && MemoryLayout<TruthV1>.offset(of: \.bin) == 112)
    precondition(MemoryLayout<TruthV1>.offset(of: \.scannerZ) == 120 && MemoryLayout<TruthV1>.offset(of: \.floorZ) == 128)
    precondition(MemoryLayout<TruthV1>.offset(of: \.flags) == 136 && TruthV1().size == 144)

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
    print("SMOOTH_OK layout 144, glide, hold, pause, arc, snap, source")
  }

  /// The engine's snapshot call, before any run has published: nothing yet,
  /// and a wrong `size` is refused.
  @MainActor static func checkTruth(runtime: URL) throws {
    let runtime = try NativeRuntime.open(library: runtime)
    guard let reader = runtime.truthReader() else { preconditionFailure("no sweepersim_native_truth_v1") }
    precondition(reader.read() == nil)
    print("TRUTH_OK symbol found, no snapshot before a run")
  }

  /// The robot's map lines (`ROBOT_MAP_*`, s50_board/map_publish.rs `RobotMap`) become the
  /// model the inset and the overlay draw: the grid, the believed pose with
  /// its true pose 0.7 s earlier, the path, the status and the fit.
  @MainActor static func checkRobotMap(runtime: URL? = nil) throws {
    func near(_ a: Double, _ b: Double, _ tolerance: Double = 1e-9) -> Bool { abs(a - b) <= tolerance }
    // A 3 x 2 box at column 510, row 600: free, wall, free; free, unknown,
    // another value. Runs 80 40 81 00 C0.
    let gridLine = "ROBOT_MAP_GRID t=10.000 x=510 y=600 w=3 h=2 cell_mm=50 size=1024 walls=1 free=3 rle=gECBAMA="
    guard case .grid(let grid)? = parseRobotMap(gridLine) else { preconditionFailure(gridLine) }
    precondition((grid.x, grid.y, grid.width, grid.height, grid.walls, grid.free) == (510, 600, 3, 2, 1, 3))
    precondition(grid.cells == [2, 1, 2, 2, 0, 3] && grid.t == 10)
    precondition(grid.cornerMM == SIMD2(-100, 4400) && grid.centreMM(1, 1) == SIMD2(-25, 4475))
    // Counts that disagree, runs that overflow the box, a box off the grid.
    for bad in [
      gridLine.replacingOccurrences(of: "walls=1", with: "walls=2"),
      gridLine.replacingOccurrences(of: "free=3", with: "free=1"),
      gridLine.replacingOccurrences(of: "w=3", with: "w=2"),
      gridLine.replacingOccurrences(of: "x=510", with: "x=1022"),
      gridLine.replacingOccurrences(of: "rle=gECBAMA=", with: "rle=gECBAM"),
      "ROBOT_MAP_POSE t=1.000 valid=1 x_mm=1 y_mm=2",
      "ROBOT_MAP_PATH t=1.000 from=0 to=2 pts=1,2",
      "ROBOT_MAP_STATUS t=1.000 state=sideways",
    ] {
      precondition(parseRobotMap(bad) == nil, bad)
    }
    precondition(
      parseRobotMap("ROBOT_MAP_STATUS t=3.000 state=unreadable file=GridMap reason=busy")
        == .status(t: 3, .unreadable(reason: "busy")))
    precondition(
      parseRobotMap("ROBOT_MAP_PATH t=4.000 from=2 to=4 pts=10,-20;30,40")
        == .path(t: 4, from: 2, to: 4, points: [SIMD2(10, -20), SIMD2(30, 40)]))
    guard case .pose(let nan)? = parseRobotMap("ROBOT_MAP_POSE t=5.000 valid=1 x_mm=1 y_mm=2 yaw=NaN path=9")
    else { preconditionFailure("pose") }
    precondition(!nan.valid && nan.pathCount == 9 && nan.truth == nil)

    // The true robot drives along x at 0.5 m/s. POSE line n is written just
    // after grid point 1.6 + 0.2 n; CORE lines come in between. The robot's
    // map is the house turned by 90 degrees about (3, 1) m: believed =
    // R(-90°) (true - (3, 1)), sent at even seconds with the true pose of
    // 0.7 s before.
    guard let api = runtime.flatMap(TraceLibrary.load) else { throw CocoaError(.executableLink) }
    let output = LinuxOutput(trace: api)
    let reference = MapReference()
    func truth(_ t: Double) -> Double { 1 + 0.5 * (t - 1.6) }
    var mapLines = [(Double, String)]()
    mapLines.append((2, "ROBOT_MAP_STATUS t=2.000 state=none file=GridMap"))
    mapLines.append((4, "ROBOT_MAP_STATUS t=4.000 state=empty"))
    mapLines.append((10, "ROBOT_MAP_STATUS t=10.000 state=ok"))
    mapLines.append((10, gridLine))
    for t in stride(from: 10.0, through: 22, by: 2) {
      let believed = (x: 1000, y: Int(((3 - truth(t - 0.7)) * 1000).rounded()))
      mapLines.append(
        (t, "ROBOT_MAP_POSE t=\(String(format: "%.3f", t)) valid=1 x_mm=\(believed.x) y_mm=\(believed.y) yaw=-1.5708 path=\(Int(t))"))
    }
    mapLines.append((10, "ROBOT_MAP_PATH t=10.000 from=0 to=2 pts=0,0;1000,-1850"))
    mapLines.append((12, "ROBOT_MAP_PATH t=12.000 from=2 to=3 pts=1000,-2850"))
    var stream = [(Double, String)]()
    for n in 0..<120 {
      let g = 1.6 + 0.2 * Double(n)
      stream.append((g + 0.001, String(format: "POSE x=%.4f y=2.0000 yaw=0.0000 rays=0", truth(g))))
      stream.append((g + 0.05 + 0.05 * Double(n % 3), String(format: "CORE virtual=%.3f wall=1", g + 0.05 + 0.05 * Double(n % 3))))
      if n % 7 == 0 { stream.append((g - 0.001, String(format: "CORE virtual=%.3f wall=1", g - 0.001))) }
    }
    // Sorting is stable: a map line at an even second comes before the POSE of that instant.
    stream = (mapLines + stream).enumerated().sorted { ($0.element.0, $0.offset) < ($1.element.0, $1.offset) }
      .map(\.element)
    for (_, line) in stream {
      reference.consume(line)
      output.consume(line)
    }
    let batch = output.take()
    precondition(batch.linux.total == 0, batch.linux.lines.joined(separator: "\n"))
    let run = LinuxRun()
    if let runtime { run.physics.attach(library: runtime) }
    run.apply(batch)
    let map = reference.map
    precondition(map.status == .ok && map.grid == grid && map.gridRevision == 1 && map.time == 22)
    precondition(map.path == [SIMD2(0, 0), SIMD2(1000, -1850), SIMD2(1000, -2850)] && !map.pathGap)
    guard let pose = map.pose, let seen = pose.truth else { preconditionFailure("pose") }
    precondition(pose.valid && pose.t == 22 && near(pose.yaw, -1.5708) && pose.pathCount == 22)
    precondition(near(seen.x, truth(21.3), 1e-9) && near(seen.y, 2) && near(seen.z, 0), "\(seen)")
    // The pose of t = 10 s and 12 s have paths of 10 and 12 points: all seven count.
    precondition(map.pairs.count == 7)
    guard let fit = map.fit else { preconditionFailure("fit") }
    precondition(near(fit.rotation, .pi / 2, 1e-6) && near(fit.translation.x, 3, 1e-6) && near(fit.translation.y, 1, 1e-6))
    precondition(fit.rms < 1e-6 && fit.peak < 1e-6 && fit.pairs == 7)
    let corner = fit.scene(SIMD2(1000, -1850))
    precondition(near(corner.x, truth(9.3), 1e-6) && near(corner.y, 2, 1e-6))
    let carried = CGPoint(x: 1000, y: -1850).applying(fit.transform)
    precondition(near(carried.x, corner.x, 1e-9) && near(carried.y, corner.y, 1e-9))

    if runtime != nil {
      precondition(run.physics.shared?.hasMap == true)
      let received = run.robotMap
      precondition(received.status == map.status && received.time == map.time)
      precondition(received.grid == grid && received.path == map.path && received.pathGap == map.pathGap)
      precondition(received.pose?.pathCount == map.pose?.pathCount && received.pairCount == 7)
      guard let shared = received.fit else { preconditionFailure("Native map fit missing") }
      precondition(shared.rms < 1e-6 && near(shared.rotation, fit.rotation, 1e-6))
      precondition(near(shared.translation.x, 3, 1e-6) && near(shared.translation.y, 1, 1e-6))
      print("SHARED_MAP_OK 7 pairs and 90 degree alignment from AP clock")
    }

    // A missed path line is noticed; a shorter path is a new map and drops the fit.
    func send(_ line: String) {
      reference.consume(line)
      output.consume(line)
      run.apply(output.take())
      if runtime != nil {
        precondition(run.robotMap.status == reference.map.status && run.robotMap.path == reference.map.path)
        precondition(run.robotMap.pathGap == reference.map.pathGap && run.robotMap.pairCount == reference.map.pairs.count)
        precondition((run.robotMap.fit == nil) == (reference.map.fit == nil))
      }
    }
    send("ROBOT_MAP_PATH t=24.000 from=7 to=8 pts=5,5")
    precondition(reference.map.pathGap && reference.map.path.count == 4 && reference.map.fit != nil)
    send("ROBOT_MAP_PATH t=26.000 from=0 to=1 pts=9,9")
    precondition(!reference.map.pathGap && reference.map.path == [SIMD2(9, 9)])
    precondition(reference.map.pairs.isEmpty && reference.map.fit == nil)
    send("ROBOT_MAP_STATUS t=28.000 state=none file=SharedMapInfo")
    precondition(reference.map.status == RobotMapStatus.none && reference.map.grid == nil && reference.map.path.isEmpty)
    run.clear()
    precondition(run.robotMap == RobotMapModel())
    print(
      "ROBOT_MAP_OK grid 3x2 at (510, 600), \(map.pairs.count) pairs, rotation "
        + String(format: "%.3f°, translation (%.3f, %.3f) m, residual %.1e m", fit.rotation * 180 / .pi,
          fit.translation.x, fit.translation.y, fit.rms))
  }

  /// Scene files as the app reads them: optional members, a mesh named
  /// relative to the scene, its display file, the engine's command through the
  /// runtime library, a start pose of the app's own, the scene list with
  /// Open Scene… remembered, and the engine's refusal shown. Needs the runtime
  /// library, no firmware image.
  @MainActor static func checkScenes(runtime: URL) throws {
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
    precondition(SceneLibrary.Entry(url: viewedScene, configured: false).title == "Named house")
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
    // The engine's refusal reaches the window instead of a silent stop.
    let run = LinuxRun()
    guard let api = TraceLibrary.load(runtime) else { throw CocoaError(.executableLink) }
    let output = LinuxOutput(trace: api)
    output.consume("FIRMWARE_ERROR scene start overlaps obstacle or boundary")
    run.apply(output.take())
    precondition(run.failure == "scene start overlaps obstacle or boundary")
    run.clear()
    precondition(run.failure == nil)
    output.consume("R16_NATIVE_ERROR mesh x: no floor")
    run.apply(output.take())
    precondition(run.failure == "mesh x: no floor")
    print("SCENES_OK optional members, relative mesh, its view or a named one, engine command, placed start, list with names remembered, refusal shown")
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
    precondition(!keys.isEmpty && keyTicks == keys.map(\.tick) && keyLevels == keys.map(\.a))
    let rises = drdy.filter { $0.a == 1 }.map(\.tick)
    precondition(!rises.isEmpty && imu == rises)
    precondition(zip(imu, imu.dropFirst()).allSatisfy { $1 - $0 == hz / 100 })
    let step = PhysicsV1.stepTicks
    precondition(samples.count > 3 && samples[0] < step)
    for (i, tick) in samples.enumerated() {
      let firstStepAtOrAfter = (UInt64(i) * (hz / 60) + step - 1) / step
      precondition(tick == samples[0] + firstStepAtOrAfter * step)
    }
    precondition(samples.last! + hz / 60 + step >= rises.last!)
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
    let run = LinuxRun(bundled: BundledImages(firmware: firmware, linuxRoot: root, frameworks: frameworks))
    precondition(run.hasLinux)
    // The robot's own MCU reports its pins from the reset on.
    run.traceMCU = true
    run.launch(
      board, library: frameworks.appendingPathComponent("libsweepersim_engine.dylib"),
      recordings: recordings)
    precondition(run.running, run.log.joined(separator: "\n"))
    func virtual() -> Double { run.counters["virtual"].flatMap(Double.init) ?? 0 }
    while run.running && virtual() < 1 { try await Task.sleep(nanoseconds: 20_000_000) }
    run.togglePause()
    precondition(run.paused)
    // Output already in flight may still arrive; after that the clock stands.
    try await Task.sleep(nanoseconds: 400_000_000)
    let frozen = virtual()
    try await Task.sleep(nanoseconds: 500_000_000)
    precondition(run.running && virtual() == frozen)
    run.sendRobotKey("A")
    run.sendUART0("echo native")
    run.togglePause()
    while run.running { try await Task.sleep(nanoseconds: 20_000_000) }
    let archive = run.rawOutputURL!
    let telemetry = archive.deletingPathExtension().appendingPathExtension("tlm")
    defer {
      try? FileManager.default.removeItem(at: archive)
      try? FileManager.default.removeItem(at: telemetry)
    }
    let text = String(decoding: try Data(contentsOf: archive), as: UTF8.self)
    precondition(run.phase == L.phaseFinished, run.phase + "\n" + String(text.suffix(600)))
    for expected in [
      "Linux version 3.4.39", "CONTROL_PAUSE on\n", "CONTROL_PAUSE off\n",
      "CONTROL_KEY key=A ack=true\n", "CONTROL_UART0 queued=12\n", "\nUART2 AP_TX=", "\nCLOCK {",
    ] {
      precondition(text.contains(expected), expected)
    }
    // Nothing has started the scanner's motor this early, so it measures nothing.
    precondition(virtual() >= 6 && run.livePose != nil)
    precondition(run.scanner == .stopped && run.scanBeams.isEmpty && run.livePose?.rays == 0)
    precondition(!run.mcuLog.isEmpty && run.liveLedPwmPct != nil)
    let traced = run.mcuRecording
    precondition(text.contains("CONTROL_TRACE on\n") && run.mcuTransfers == traced.total)
    for channel in [Channel.console, .tx, .rx, .spi, .drdy] {
      let list = traced.channels[channel] ?? []
      precondition(!list.isEmpty, channel.title)
      precondition(zip(list, list.dropFirst()).allSatisfy { $0.tick <= $1.tick }, channel.title)
    }
    try checkTelemetry(telemetry, drdy: traced.channels[.drdy]!, keys: traced.channels[.keys] ?? [])
    // The console channel carries the text of the MCU log lines.
    let spoken = Set(run.mcuLog.map { $0.trimmingCharacters(in: .whitespaces) })
    let first = traced.consoleLines.first?.trimmingCharacters(in: .whitespaces) ?? ""
    precondition(spoken.contains(first), first + " / " + (run.mcuLog.first ?? ""))
    precondition(traced.all.first!.tick < 72_000 && traced.all.last!.tick > 5 * 72_000_000)
    let bounded = Recording(api: traced.api)
    bounded.limit = 1000
    bounded.append((0..<2500).map { [UInt64($0), UInt64($0 % 2 == 0 ? 2 : 4), 1, 2] })
    precondition(bounded.total == 2500 && bounded.all.count <= 1000 && bounded.all.last?.tick == 2499)
    precondition(bounded.count(.tx) + bounded.count(.spi) == bounded.all.count)
    precondition(bounded.all.first?.id == 2500 - bounded.all.count)
    // The app asks for the robot's map before the first tick; six seconds
    // is before the robot's application has mapped anything.
    precondition(text.contains("CONTROL_ROBOT_MAP every=2.000\n") && text.contains("\nROBOT_MAP_STATUS t=2."))
    precondition(run.robotMap.status != nil && run.robotMap.grid == nil, "\(String(describing: run.robotMap.status))")
    print("ROBOT_MAP_BOARD_OK status \(run.robotMap.status!) at \(run.robotMap.time ?? 0) s")
    print(
      "MCU_TRACE_OK \(traced.total) transfers from tick \(traced.all.first!.tick): "
        + [Channel.console, .tx, .rx, .spi, .drdy].map { "\($0.title) \(traced.count($0))" }
        .joined(separator: ", "))
    print(
      "NATIVE_BOARD_OK \(virtual()) s in process, pause held at \(frozen) s, "
        + "\(run.mcuLog.count) MCU lines, \(text.utf8.count) B archived")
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
      let run = LinuxRun(bundled: bundled)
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
      while run.running { try await Task.sleep(nanoseconds: 10_000_000) }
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
      let run = LinuxRun(bundled: bundled)
      run.apply(SessionSetup(robot: robot, bundled: bundled))
      var job = try run.setup.request(scene: scene, bundled: bundled)
      precondition(job.kind == .firmware)
      job.seconds = 3
      run.launch(job, library: runtime, recordings: scratch.appendingPathComponent("recordings"))
      run.sendRobotKey("A")
      while run.running { try await Task.sleep(nanoseconds: 10_000_000) }
      precondition(run.failure == nil && run.phase == L.phaseFinished, run.failure ?? run.phase)
      let moved = run.livePose.map { hypot($0.x - 2, $0.y - 2) } ?? 0
      let hits = run.scanBeams.filter { $0.distance > 0 }.count
      print(String(
        format: "ROBOT_DEMO %@ moved %.3f m, rays %d, beams %d, hits %d, scanner %@", robot.value, moved,
        run.livePose?.rays ?? 0, run.scanBeams.count, hits, String(describing: run.scanner)))
      precondition(moved > 0.05, "\(robot.value) does not drive")
    }
  }

  /// A run that fails leaves its sentence in the recording made for it, whether
  /// it failed to open or to load.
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
      let run = LinuxRun()
      run.launch(
        SessionRequest(
          kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(empty)]),
        library: runtime, recordings: recordings)
      try await until { !run.running }
      let sentence = run.failure!
      // The recording is closed by the thread that writes it.
      func recorded() -> String {
        let files = (try? fm.contentsOfDirectory(at: recordings, includingPropertiesForKeys: nil)) ?? []
        return files.filter { $0.pathExtension == "stdout" }
          .compactMap { try? String(contentsOf: $0, encoding: .utf8) }.joined()
      }
      try await until { recorded().contains(sentence) }
    }
    print("RECORDED_FAILURES_OK")
  }

  // MARK: The MCU bench

  @MainActor static func benchIdle(_ run: LinuxRun) async throws {
    // Loading, a step or a run in flight; a failed bench is not running.
    while run.running && (run.bench == nil || run.benchBusy) {
      try await Task.sleep(nanoseconds: 5_000_000)
    }
  }

  @MainActor static func until(line: UInt = #line, _ condition: () -> Bool) async throws {
    let start = ProcessInfo.processInfo.systemUptime
    while !condition() {
      precondition(ProcessInfo.processInfo.systemUptime - start < 30, "timed out, line \(line)")
      try await Task.sleep(nanoseconds: 5_000_000)
    }
  }

  /// Start the bench on `image` in the MCU's place, in `scene`.
  @MainActor static func launchBench(
    _ run: LinuxRun, image: URL, scene: URL, library: URL
  ) {
    run.launch(
      SessionRequest(
        kind: .bench, robot: "roborock_s50", scene: scene, slots: ["mcu": .vendorImage(image)]),
      library: library,
      recordings: FileManager.default.temporaryDirectory.appendingPathComponent("bench recordings"))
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
    let run = LinuxRun()
    run.apply(setup)
    precondition(run.isBench && run.hasBoard && !run.hasLinux)
    launchBench(run, image: flash, scene: house, library: runtime)
    try await benchIdle(run)
    // The bench keeps no recording of its states: they have no end.
    precondition(run.rawOutputURL == nil, "the bench records")
    precondition(run.running && run.paused && run.failure == nil, run.failure ?? "bench")
    precondition(run.bench!.ticks == 0 && run.bench!.regs[15] == 0x0800_0008)
    precondition(run.bench!.regs[13] == 0x2001_0000 && run.benchCanPlace)
    precondition(run.scanBeams.count == 360 && run.livePose != nil)
    // The house's own start.
    let start = [run.livePose!.x, run.livePose!.y]

    run.stepBench(1)
    try await benchIdle(run)
    precondition(run.bench!.ticks == 1 && run.bench!.regs[15] == 0x0800_000a && run.bench!.regs[0] == 1)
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
    let frozen = run.bench!.ticks
    try await Task.sleep(nanoseconds: 100_000_000)
    precondition(run.bench!.ticks == frozen)

    // A drive command starts a paused bench; the brake does not.
    run.driveBench(0.18, 0)
    try await until { (run.bench?.ticks ?? 0) > frozen + 10_000_000 }
    precondition(run.bench?.motion?.command == [0.18, 0])
    run.togglePause()
    try await benchIdle(run)
    run.driveBench(0, 0)
    try await until { run.bench?.motion?.command == [0, 0] }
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
    run.runBench(until: .reply)
    precondition(run.benchUntil == .reply && !run.paused)
    try await Task.sleep(nanoseconds: 60_000_000)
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
    let run = LinuxRun()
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
      try await until { run.bench?.motion?.command == [speed, turn] }
    }
    var state: Snapshot { run.bench! }

    try await start()
    precondition(run.paused && state.ticks == 0 && state.regs[15] == 0x0800_3954)
    try await step(1)
    precondition(state.ticks == 1 && state.regs[15] == 0x0800_3956)
    try await step(72_000)
    precondition(state.ticks == 72_001)
    print("RESET_STEP_OK PC 0x08003954 -> 0x08003956, +1 tick, +72000 ticks")
    try await start()
    try await goal(.reply)
    precondition(run.paused && state.version && state.ready)
    precondition(state.vtor == 0x0800_8800 && state.hclk == 72_000_000)
    precondition(run.mcuRecording.consoleLines.contains { $0.contains("Full RAM Test OK") })
    let registers = state.peripherals
    precondition(registers.count == 13 && registers.allSatisfy { $0 != nil })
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
    let straight = run.mcuRecording.reports.last!
    precondition(straight.wheels.allSatisfy { $0 > 0 })
    precondition(run.mcuRecording.count(.left) > 0 && run.mcuRecording.count(.right) > 0)
    try await drive(0, 0.7)
    try await step(2 * 72_000_000)
    let turning = run.mcuRecording.reports.last!
    precondition(turning.wheels[0] < straight.wheels[0] && turning.wheels[1] > straight.wheels[1])
    precondition(turning.values[5]! > 0)
    try await drive(0, 0)
    try await step(72_000_000)
    let end = state.motion!
    precondition(end.received == run.mcuRecording.reports.count && end.wheels.allSatisfy { abs($0) < 0.001 })
    print("MOTION_OK TLV7=\(end.received), pulses=\(end.pulses), stop")

    try await start()
    let history = run.mcuRecording.scan
    precondition(state.lidar?.total == 0 && history.beams.count == 360)
    try await step(40_000)
    try await step(14_400_000)
    precondition(history.beams.count == 360 && state.lidar!.total > 0)
    print("LIDAR_OK \(state.lidar!.total) acquired, hits=\(history.hits)")

    run.benchSpeed = 0
    for (name, probe) in [("wall", sceneFile.wall), ("stairs", sceneFile.stairs)] {
      guard let at = probe else {
        print("SENSOR_SKIPPED \(name): the scene has no such pose")
        continue
      }
      var closed: UInt64?
      var drive = [(tick: UInt64, duty: Double, speed: Double)]()
      var brake = false
      try await start(at: at)
      var watching = true
      func see(_ next: Snapshot?) {
        guard let next else { return }
        for event in next.sensors?.changes ?? [] {
          if closed == nil && event.text.contains("Bumper On") { closed = event.tick }
          if event.text.contains("NEED BRAKE") { brake = true }
        }
        if let sample = run.mcuRecording.scan.drive(next) { drive.append(sample) }
      }
      // Told before each new state, it sees the one that is about to go.
      func follow() {
        withObservationTracking { _ = run.bench } onChange: {
          MainActor.assumeIsolated {
            guard watching else { return }
            see(run.bench)
            follow()
          }
        }
      }
      follow()
      run.driveBench(0.18, 0)
      try await until { !run.running || (run.bench?.ticks ?? 0) >= 432_000_000 }
      run.togglePause()
      try await benchIdle(run)
      watching = false
      see(run.bench)
      let io = state.sensors!
      let m = state.motion!
      precondition(m.command == [0.18, 0] && run.paused)
      if name == "wall" {
        precondition(io.bumper == 3 && io.cliff == 0 && io.tlv[0] == [1, 1])
        // The firmware answers the closed switches by cutting the drive: 100 ms
        // after they closed the duty is zero and the wheels stand still.
        precondition(drive.contains { $0.tick < closed! && $0.duty > 0.3 })
        let settled = drive.filter { $0.tick > closed! + 7_200_000 }
        precondition(!settled.isEmpty && settled.allSatisfy { $0.duty == 0 && abs($0.speed) < 0.001 })
        precondition(m.duty == [0, 0])
      } else {
        precondition(io.bumper == 0 && io.cliff == 3 && io.tlv[1] == [0, 17])
        precondition(m.duty == [0, 0] && brake)
      }
      print("SENSOR_OK \(name) PD8/10=\(io.bumper) missing=\(io.cliff) PWM=\(m.duty)")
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
      try checkLinuxOutput(api: trace)
      checkQuietRun(api: trace)
      try checkRobotsReadOnce()
      try checkLinuxEvents(api: trace)
      try checkTraceRetention(api: trace)
      try checkBenchView(api: trace)
      try checkBrushes(api: trace, runtime: viewLibrary)
      checkTrailShape(api: trace)
    }
    if let viewLibrary { try checkRobotMap(runtime: viewLibrary) }
    checkSceneCamera()
    checkMapLayer()
    try checkRooms(runtime: viewLibrary)
    checkTraceDemand()
    checkMiddleMap()
    try checkReferenceScan(runtime: viewLibrary)
    if let viewLibrary { try await checkComparisonScan(runtime: viewLibrary) }
    try checkFollowFrames()
    try checkLidarDepth()
    try checkSmoothing()
    checkPhysicsPanel()
    try checkMechanics()
    checkMapContrast()
    let args = CommandLine.arguments
    if args.count >= 2 { try checkRobotLiveSymbol(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { checkSharedView(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkRigSymbol(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkPhysicsHistory(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkTruth(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkSoftSkin(runtime: URL(fileURLWithPath: args[1])) }
    if args.count >= 2 { try checkScenes(runtime: URL(fileURLWithPath: args[1])) }
    try checkSessionSetup()
    if let viewLibrary { try checkEveryChoiceOpens(runtime: viewLibrary) }
    if let viewLibrary { try await checkProcessorSelection(runtime: viewLibrary) }
    if let viewLibrary { try await checkRecordedFailures(runtime: viewLibrary) }
    if let viewLibrary { try await checkBench(runtime: viewLibrary) }
    // With the runtime library alone, only the checks that need no firmware.
    guard args.count >= 3 else {
      print("SKIPPED the board and MCU firmware checks: SWEEPERSIM_FIRMWARE is not set")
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
  }
}
