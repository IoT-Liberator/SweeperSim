// SPDX-License-Identifier: Apache-2.0
import AppKit

extension SessionChecks {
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

  /// The save panel takes no file a run would refuse: the telemetry or its events.
  @MainActor static func checkRecordingChoice() throws {
    let fm = FileManager.default
    let folder = fm.temporaryDirectory.appendingPathComponent("choice-\(UUID().uuidString)")
    try fm.createDirectory(at: folder, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: folder) }
    let file = folder.appendingPathComponent("run.tlm"), panel = NewRecordingOnly()
    try panel.panel(self, validate: file)
    for taken in [file, RunRecording.events(beside: file)] {
      try Data().write(to: taken)
      precondition((try? panel.panel(self, validate: file)) == nil, "the panel takes \(taken.lastPathComponent)")
      try fm.removeItem(at: taken)
    }
    print("RECORDING_CHOICE_OK")
  }

  /// A file that is no telemetry stream is given up, not read again and again.
  @MainActor static func checkBrokenTelemetry(runtime: URL) async throws {
    let file = FileManager.default.temporaryDirectory.appendingPathComponent("broken-\(UUID().uuidString).tlm")
    try Data(repeating: 0xff, count: 64).write(to: file)
    defer { try? FileManager.default.removeItem(at: file) }
    let follower = PowerFollower(library: runtime)
    try await until(within: 5) {
      follower.follow(file)
      return follower.broken
    }
    print("BROKEN_TELEMETRY_OK")
  }

  /// A run that does not open or does not load leaves no recording.
  @MainActor static func checkRecordedFailures(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("failures \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let empty = scratch.appendingPathComponent("library")
    try Data("x".utf8).write(to: empty)
    let room = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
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
    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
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

  /// A run of the app and the same run on the command line record the same
  /// lines; only the summary's times differ.
  @MainActor static func checkRecordingEqualsCommandLine(runtime: URL, command: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("recording \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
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

  /// A run of libraries takes a speed, a step and a reset, as the engine says.
  @MainActor static func checkRunControls(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("controls \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
    let library = runtime.deletingLastPathComponent().appendingPathComponent("libminimal_universal.dylib")
    let run = RobotRun()
    run.speed = 4
    run.launch(
      SessionRequest(kind: .firmware, robot: "roborock_s50", scene: scene, slots: ["all": .firmwareLibrary(library)]),
      library: runtime, recordings: scratch)
    try await until { (run.virtualSeconds ?? 0) > 0.2 }
    precondition(run.controls == RunControls(pace: true, step: true) && run.askedSpeed == 4)
    run.stepRun()
    try await until { run.paused && !run.stepping }
    try await Task.sleep(for: .milliseconds(200))
    let before = run.virtualSeconds!
    run.stepRun()
    try await until { !run.stepping && (run.virtualSeconds ?? 0) > before }
    precondition(abs(run.virtualSeconds! - before - 0.001) < 1e-6, "\(before) to \(run.virtualSeconds!)")
    let first = run.rawOutputURL
    run.reset()
    try await until { run.running && run.rawOutputURL != nil && run.rawOutputURL != first }
    precondition(!run.paused && run.failure == nil, run.failure ?? "reset")
    run.stop()
    try await until { !run.running }
    precondition(run.canReset)
    print("RUN_CONTROLS_OK")
  }
}
