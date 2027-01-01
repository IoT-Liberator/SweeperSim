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
    for taken in [file, NewRecordingOnly.events(beside: file)] {
      try Data().write(to: taken)
      precondition((try? panel.panel(self, validate: file)) == nil, "the panel takes \(taken.lastPathComponent)")
      try fm.removeItem(at: taken)
    }
    print("RECORDING_CHOICE_OK")
  }

  /// The files of the runs the app recorded by itself.
  static func recordings() -> Set<URL> {
    let folder = AppPlaces.override!.recordings
    return Set((try? FileManager.default.contentsOfDirectory(at: folder, includingPropertiesForKeys: nil)) ?? [])
  }

  /// A run that does not open or does not load leaves no recording. At the
  /// first start the built-in scene opens instead; later the run shown stays.
  @MainActor static func checkRecordedFailures(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("failures \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let empty = scratch.appendingPathComponent("library")
    try Data("x".utf8).write(to: empty)
    for (name, scene) in [("open", scratch.appendingPathComponent("no house")), ("load", room)] {
      let bad = ["robot": "roborock_s50", "scene": scene.path, "whole": empty.path]
      var before = recordings()
      let run = try await RobotRun.open()
      var shown: URL?
      run.showsScene = { shown = $0 }
      run.launch(bad)
      try await until { (run.virtualSeconds ?? 0) > 0 }
      precondition(run.running && run.failure != nil && shown != nil, "\(name): \(run.phase)")
      await finish(run)
      let built = recordings().subtracting(before)
      precondition(built.count == 2, "\(name): the built-in run and the one that did not start left \(built)")

      before = recordings()
      let (kept, log, seconds) = (run.shownRun, run.rawOutputURL, run.virtualSeconds)
      run.failure = nil
      run.launch(bad)
      try await until { !run.running }
      precondition(run.phase == L.phaseError && run.failure != nil, run.phase)
      precondition(
        run.shownRun == kept && run.rawOutputURL == log && run.virtualSeconds == seconds,
        "\(name): the run before is gone")
      let files = recordings().subtracting(before)
      precondition(files.isEmpty, "\(name): a run that did not start left \(files)")
    }
    print("RECORDED_FAILURES_OK")
  }

  /// A quit is answered once the run's files are whole, during the load and
  /// while it runs.
  @MainActor static func checkFilesClosedAtQuit(runtime: URL) async throws {
    for (name, seconds) in [("loading", 0.0), ("running", 0.5)] {
      let before = recordings()
      let run = try await RobotRun.open()
      run.launch(libraryRun(runtime))
      if seconds > 0 { try await until { (run.virtualSeconds ?? 0) >= seconds } }
      var answers = [(summed: Bool, indexed: Bool)]()
      run.shutDown(within: 20) {
        let files = recordings().subtracting(before)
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
    let scene = room, library = example(beside: runtime)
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
    let run = try await RobotRun.open()
    run.launch(libraryRun(runtime))
    try await until { (run.virtualSeconds ?? 0) >= 2.5 }
    await finish(run)
    precondition(run.phase == L.phaseStopped && run.failure == nil, run.failure ?? run.phase)
    let ours = run.rawOutputURL!
    let (app, line) = try (
      String(contentsOf: ours, encoding: .utf8).split(separator: "\n"),
      String(contentsOf: theirs, encoding: .utf8).split(separator: "\n"))
    // Every line of the command line's run, but for its end and summary, is in
    // the app's.
    precondition(line.count > 10 && app.count >= line.count, "\(app.count) lines against \(line.count)")
    for i in 1..<line.count - 2 { precondition(app[i] == line[i], "line \(i): \(app[i]) | \(line[i])") }
    print("RECORDING_OK \(line.count - 3) lines equal the command line's")
  }

  /// A run of libraries takes a speed, a step and a reset, as the engine says.
  @MainActor static func checkRunControls(runtime: URL) async throws {
    let run = try await RobotRun.open()
    run.speed = 4
    run.launch(libraryRun(runtime))
    try await until { (run.virtualSeconds ?? 0) > 0.2 }
    precondition(run.controls == RunControls(pace: true, step: true) && run.askedSpeed == 4)
    run.stepRun()
    try await until { run.paused && !run.stepping }
    try await Task.sleep(for: .milliseconds(200))
    let before = run.virtualSeconds!
    run.stepRun()
    try await until { !run.stepping && (run.virtualSeconds ?? 0) > before }
    try await Task.sleep(for: .milliseconds(200))
    precondition(abs(run.virtualSeconds! - before - 0.001) < 1e-6, "\(before) to \(run.virtualSeconds!)")
    let first = run.rawOutputURL
    run.reset()
    try await until { run.running && run.rawOutputURL != nil && run.rawOutputURL != first }
    precondition(!run.paused && run.failure == nil, run.failure ?? "reset")
    await finish(run)
    precondition(run.canReset)
    // A pause asked for while the run starts holds once it has.
    run.launch(libraryRun(runtime))
    run.togglePause()
    try await until { !run.launching && run.paused }
    await finish(run)
    print("RUN_CONTROLS_OK")
  }
}
