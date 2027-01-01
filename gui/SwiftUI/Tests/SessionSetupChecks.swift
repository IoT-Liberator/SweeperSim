// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The session screen as the checks use it.
extension RobotRun {
  /// From a new draft to "Start session", as the screen's clicks go.
  func setUp(_ edit: (RobotRun) throws -> Void) throws {
    try changeForm("open")
    try edit(self)
    try changeForm("apply")
    takeChoice()
  }

  func row(motion: Bool) -> SetupForm.Row? { form?.rows.first { $0.motion == motion } }

  /// Choose the line `title` of the motor controller's picker, or of the other.
  func pick(motion: Bool, _ title: String) throws {
    let rows = form!.rows
    let row = rows.firstIndex { $0.motion == motion }!
    try changeForm(["processor": [row, rows[row].options.firstIndex(of: title)!]])
  }

  /// Choose line `line` of the robot list.
  func pickRobot(_ line: Int) throws { try changeForm(["robot": line]) }

  /// Choose a description of the user's own, as a dropped one is.
  func pickRobot(file: URL) throws {
    _ = try handle.job(["read_robot": file.path])!.result().get()
    try changeForm(["robot_file": file.path])
  }

  func field(_ name: String) -> SetupForm.Field? { form?.files.first { $0.file == name } }
  /// The files on screen.
  var fields: [String] { form?.files.map(\.file) ?? [] }
  func give(_ name: String, _ file: URL?) throws { try changeForm(["file": [name, file?.path ?? ""]]) }
}

/// The session screen's choices: what is preselected, what each combination
/// shows and refuses, a robot change and what persists. No image is read and
/// nothing is run.
extension SessionChecks {
  @MainActor static func checkSessionSetup() async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("setup \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let full = BundledImages(firmware: "/images/flash", linuxRoot: "/images/linux")
    let bare = BundledImages(firmware: nil, linuxRoot: "")
    let records = RobotRecord.all
    let libraries = L.settingsNativeLibrary, mcu = L.settingsEmulatedMcu
    let cpu = L.settingsEmulatedCpu, alone = L.settingsNotSimulated

    // Preselection: the emulated board needs both bundled images, which are
    // shown as paths; else libraries run as firmware, with the examples.
    for images in [bare, BundledImages(firmware: "/images/flash", linuxRoot: nil),
                   BundledImages(firmware: nil, linuxRoot: "/images/linux")] {
      let native = try await RobotRun.open(bundled: images)
      precondition(!native.hasBoard && !native.isBench && native.robot.value == "roborock_s50")
      // The views of the motor controller stay; its pins need a board.
      precondition(native.motorController && !native.hasAnalyzer)
      precondition(native.fields == ["mcu_library", "navigation_library"], "\(native.fields)")
      precondition(native.field("mcu_library")!.value == L.settingsBundledExample(name: "libsweep_s50.dylib"))
      precondition(native.field("navigation_library")!.back == nil && native.form?.refusal == nil)
      precondition(native.mcuFile == "libsweep_s50.dylib")
    }
    let oem = try await RobotRun.open(bundled: full)
    precondition(oem.hasBoard && oem.hasLinux && !oem.localMCU && oem.mcuFile == "flash")
    precondition(oem.hasAnalyzer && oem.tellsMap && oem.consoleTakesInput && oem.motorController)
    let form = oem.form!
    precondition(form.robots == records.map(\.title) && form.robot == 0, "\(form.robots)")
    precondition(form.rows.map(\.motion) == [true, false])
    precondition(form.rows[0].options == [libraries, mcu] && form.rows[1].options == [libraries, cpu, mcu, alone])
    precondition(oem.fields == ["mcu_image", "boot_directory", "kernel"], "\(oem.fields)")
    precondition(oem.field("mcu_image")!.value == "/images/flash" && oem.field("boot_directory")!.directory)
    precondition(oem.field("kernel")!.value == L.settingsKernelDefault && oem.field("kernel")!.back == nil)
    precondition(form.mapSaving == false && form.wholeRobot == nil && form.libraryBoard == nil && form.refusal == nil)

    // A chosen kernel goes back to the default.
    try oem.give("kernel", scratch.appendingPathComponent("my kernel"))
    precondition(oem.field("kernel")!.back == L.btnUseDefault)
    try oem.changeForm(["back": "kernel"])
    precondition(oem.field("kernel")!.path.isEmpty)

    // Each form of an emulated processor takes its own files.
    try oem.pick(motion: false, mcu)
    precondition(oem.fields == ["mcu_image", "linux_image"] && oem.form?.mapSaving == nil)
    precondition(oem.field("linux_image")!.warning == nil && oem.form!.refusal!.contains("flash image"))
    try oem.give("linux_image", scratch.appendingPathComponent("my disk.img"))
    precondition(
      oem.field("linux_image")!.warning
        == "The robot probably changes this file. Keep a backup of the original image.")
    precondition(oem.field("linux_image")!.back == L.btnClear && oem.form?.refusal == nil)

    // An emulated STM32 with a navigation library on the board, which is the
    // user's own.
    try oem.pick(motion: false, libraries)
    precondition(oem.fields == ["mcu_image", "navigation_library"], "\(oem.fields)")
    precondition(oem.form?.refusal == L.errorNoNavLibrary && oem.form?.mapSaving == nil)
    // An MCU library with the emulated R16.
    try oem.pick(motion: false, cpu)
    try oem.pick(motion: true, libraries)
    precondition(oem.form?.refusal == L.errorNoMcuLibrary && oem.field("mcu_library")!.library)

    // Libraries: the whole robot's, one for each processor, or on the board.
    try oem.pick(motion: false, libraries)
    precondition(oem.form?.wholeRobot == false && oem.form?.libraryBoard == false)
    try oem.changeForm(["whole_robot": true])
    precondition(oem.fields == ["robot_library"] && oem.form?.libraryBoard == nil)
    try oem.changeForm(["whole_robot": false])
    try oem.changeForm(["library_board": true])
    precondition(oem.form!.board && oem.form?.refusal != nil)

    // The bench is the emulated MCU alone; choosing a library leaves it.
    try oem.pick(motion: false, alone)
    precondition(oem.row(motion: true)!.options[oem.row(motion: true)!.selected] == mcu)
    precondition(oem.form!.bench && oem.fields == ["mcu_image"] && oem.form?.refusal == nil)
    try oem.pick(motion: true, libraries)
    precondition(!oem.form!.bench)

    // A chosen recording and the electrical channels, which only a board has.
    let record = scratch.appendingPathComponent("mine.tlm")
    try oem.pick(motion: false, cpu)
    try oem.changeForm(["record": record.path])
    try oem.changeForm(["power": true])
    precondition(oem.form?.record == record.path && oem.form?.power == true && oem.form!.board)
    try oem.pick(motion: false, alone)
    precondition(oem.form?.refusal == L.errorBenchNoRecord && !oem.form!.board)
    precondition(NewRecordingOnly.events(beside: record) == scratch.appendingPathComponent("mine.jsonl"))
    // A recording is one draft's.
    try oem.changeForm("open")
    precondition(oem.form?.record == "")

    // What cannot start says why, with no images to fall back on.
    let missing = try await RobotRun.open(bundled: bare)
    try missing.pick(motion: false, cpu)
    precondition(missing.form!.refusal!.contains("boot directory"), missing.form?.refusal ?? "")
    try missing.give("boot_directory", scratch)
    precondition(missing.form?.refusal == L.errorNoMcuLibrary)  // With the emulated R16.
    try missing.pick(motion: true, mcu)
    precondition(missing.form!.refusal!.contains("flash image"))
    try missing.pick(motion: false, alone)
    precondition(missing.form!.refusal!.contains("flash image"))

    // A robot change: libraries only, and the S50 finds its choices again.
    let changed = try await RobotRun.open(bundled: full)
    let flash = scratch.appendingPathComponent("my flash.bin")
    try changed.setUp { try $0.give("mcu_image", flash) }
    for line in 1..<records.count {
      try changed.setUp { try $0.pickRobot(line) }
      guard changed.form!.librariesOnly != nil else { continue }
      precondition(!changed.hasBoard && !changed.isBench, records[line].name)
      // The example is the whole robot.
      precondition(changed.fields == ["robot_library"] && changed.form?.wholeRobot == true, "\(changed.fields)")
      precondition(changed.mcuFile == "libminimal_universal.dylib" && changed.form?.refusal == nil)
    }
    try changed.setUp { try $0.pickRobot(1) }
    let own = scratch.appendingPathComponent("own.dylib")
    try changed.setUp {
      try $0.changeForm(["whole_robot": false])
      try $0.give("navigation_library", own)
    }
    try changed.setUp { try $0.pickRobot(2) }
    precondition(changed.field("navigation_library")?.path != own.path)
    try changed.setUp { try $0.pickRobot(1) }
    // Without a library of the reader's on screen, one for the whole robot is
    // offered again, as on Linux and Windows; the file is still there.
    try changed.setUp { try $0.changeForm(["whole_robot": false]) }
    precondition(changed.field("navigation_library")?.path == own.path)
    try changed.setUp { try $0.pickRobot(0) }
    precondition(changed.hasBoard && changed.hasLinux && changed.field("mcu_image")?.path == flash.path)

    try checkOneProcessor(changed, image: flash)
    try await checkOwnDescriptions(scratch: scratch, full: full)
    try await checkSavedBoard(scratch: scratch, full: full)

    // The packaged scenes of a bundle are offered under their names, the first
    // the default: a second one is there once the list names it.
    let app = scratch.appendingPathComponent("Packaged.bundle", isDirectory: true)
    let resources = app.appendingPathComponent("Contents/Resources/scenes", isDirectory: true)
    try fm.createDirectory(at: resources.appendingPathComponent("made"), withIntermediateDirectories: true)
    let bundleID = ["CFBundleIdentifier": "org.iot-liberator.sweepersim.packaged-checks"]
    try PropertyListSerialization.data(fromPropertyList: bundleID, format: .xml, options: 0)
      .write(to: app.appendingPathComponent("Contents/Info.plist"))
    for (path, name) in [("made/house.json", "First"), ("second.json", "Second")] {
      try Data(#"{"name":"\#(name)"}"#.utf8).write(to: resources.appendingPathComponent(path))
    }
    try Data("# comment\nmade/house.json\nsecond.json\n".utf8)
      .write(to: resources.appendingPathComponent("packaged.txt"))
    let standard = resources.appendingPathComponent("made/house.json").standardizedFileURL
    let room = resources.appendingPathComponent("second.json").standardizedFileURL

    // Persistence: a house picked here is remembered as any opened scene.
    let suite = "org.iot-liberator.sweepersim.setup-checks.\(UUID().uuidString)"
    let defaults = UserDefaults(suiteName: suite)!
    defer { defaults.removePersistentDomain(forName: suite) }
    func reopened() -> SceneLibrary {
      SceneLibrary(bundle: Bundle(url: app)!, defaults: defaults, environment: [:])
    }
    let scenes = reopened()
    await scenes.refresh?.value
    precondition(scenes.entries.map(\.title) == ["First", "Second"] && scenes.entries.allSatisfy(\.configured))
    precondition(scenes.current?.path == standard.path)
    scenes.open(room)
    precondition(reopened().current?.path == room.path)
    scenes.open(standard)
    precondition(reopened().current?.path == standard.path)
    print("SESSION_SETUP_OK preselection, every combination's job, refusals, robot change, houses, persistence")
  }


  /// A description of the user's own is offered what its contents say, not
  /// what its name is.
  @MainActor private static func checkOwnDescriptions(scratch: URL, full: BundledImages) async throws {
    let s50 = try String(contentsOf: URL(fileURLWithPath: "robots/s50/robot.sdf"), encoding: .utf8)
    func described(_ name: String, _ text: String) throws -> URL {
      let file = scratch.appendingPathComponent("\(name).sdf")
      try text.write(to: file, atomically: true, encoding: .utf8)
      return file
    }
    let run = try await RobotRun.open(bundled: full)
    // A renamed S50 has every choice of the S50: nothing goes by its name.
    let renamed = try described(
      "renamed", s50.replacingOccurrences(of: "<model name=\"roborock_s50\">", with: "<model name=\"nobody\">"))
    try run.setUp { try $0.pickRobot(file: renamed) }
    precondition(run.robot.value == renamed.path && run.robot.title == "renamed.sdf")
    precondition(run.form?.robots.last == "renamed.sdf")
    // With no choice of its own it starts on libraries, whatever the last robot ran.
    precondition(!run.hasBoard && run.fields == ["mcu_library", "navigation_library"], "\(run.fields)")
    precondition(
      run.form!.rows[1].options == [
        L.settingsNativeLibrary, L.settingsEmulatedCpu, L.settingsEmulatedMcu, L.settingsNotSimulated,
      ], "a renamed S50 has every choice")
    // Coupled processors are offered alike only, as the engine lists them.
    let tight = try described(
      "tight", s50.replacingOccurrences(of: "tightly_coupled=\"false\"", with: "tightly_coupled=\"true\""))
    try run.setUp {
      try $0.pickRobot(file: tight)
      try $0.pick(motion: false, L.settingsNativeLibrary)
    }
    precondition(run.localMCU || !run.hasBoard)
    try run.setUp { try $0.pick(motion: true, L.settingsEmulatedMcu) }
    precondition(run.hasLinux && !run.localMCU)

    // One processor that navigates and drives: no MCU to fill, nor its circuits.
    var k10 = s50
    let from = k10.range(of: "<sim:processors")!.lowerBound
    let to = k10.range(of: "</sim:circuits>")!.upperBound
    k10.replaceSubrange(from..<to, with: """
      <sim:processors tightly_coupled="false">
        <sim:processor name="linux" chip="RK3308" role="both"/>
      </sim:processors>
      """)
    k10 = k10.replacingOccurrences(of: "<sim:board>s50_mainboard</sim:board>", with: "")
    let single = try described("single", k10)
    try run.setUp { try $0.pickRobot(file: single) }
    precondition(run.form?.wholeRobot == nil && run.fields == ["navigation_library"], "\(run.fields)")
    precondition(!run.motorController && run.field("navigation_library")!.path.hasSuffix("libminimal_universal.dylib"))

    // One that cannot be read says why and changes nothing.
    let broken = try described("broken", "not a description")
    precondition((try? run.pickRobot(file: broken)) == nil)
    precondition(run.robot.value == single.path)
  }

  /// "Save paths" keeps the board on screen, and loading brings it back.
  @MainActor private static func checkSavedBoard(scratch: URL, full: BundledImages) async throws {
    var places = AppPlaces.override!
    places.preferences = scratch.appendingPathComponent("kept")
    let run = try await RobotRun.open(bundled: full, places: places)
    defer { run.handle.close() }
    func job(_ what: Any) throws -> String { try run.handle.job(what)!.result().get() }
    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
    let (flash, disk) = (scratch.appendingPathComponent("flash"), scratch.appendingPathComponent("disk"))
    try Data("x".utf8).write(to: flash)
    try Data("x".utf8).write(to: disk)
    let present = try job(["board": "present"])
    precondition(present == "false")
    try run.changeForm("open")
    try run.pick(motion: false, L.settingsEmulatedMcu)
    try run.give("linux_image", disk)
    try run.give("mcu_image", flash)
    let saved = run.form!
    _ = try job(["board": ["save": ["scene": scene.path]]])
    let kept = try job(["board": "present"])
    precondition(kept == "true")
    try run.changeForm("open")
    precondition(run.form != saved)
    let text = try job(["board": "load"])
    try run.changeForm(["loaded": text])
    precondition(run.form == saved, "the saved board is not the one chosen")
    precondition(text.contains("room.json"))
    _ = try job(["board": "remove"])
    precondition((try? job(["board": "load"])) == nil)
  }

  /// A robot with one processor takes a library or its image, and its run has
  /// none of the views of a motor controller.
  @MainActor private static func checkOneProcessor(_ run: RobotRun, image: URL) throws {
    let line = RobotRecord.all.firstIndex { $0.name == "switchbot_k10_plus" }!
    try run.setUp { try $0.pickRobot(line) }
    precondition(run.robot.engine?.buttons == ["start", "dock"])
    precondition(run.robot.engine?.removable.map(\.id) == ["bin", "cloth", "tank"])
    precondition(run.robot.engine?.removable.map(\.fitted) == [true, false, false])
    precondition(!run.hasBoard && !run.motorController && run.tellsMap && !run.consoleTakesInput)
    precondition(run.panelKeys.map(\.id) == ["start", "dock"])
    // Where this computer cannot run the processor, no image is offered.
    if run.row(motion: false)!.options.contains(L.settingsFlashImage) {
      try run.setUp { try $0.pick(motion: false, L.settingsFlashImage) }
      precondition(run.fields == ["linux_image"] && run.field("linux_image")!.warning == nil)
      precondition(run.form?.refusal != nil)
      try run.setUp { try $0.give("linux_image", image) }
      precondition(run.field("linux_image")!.warning != nil && run.form?.refusal == nil)
      precondition(run.hasBoard && !run.motorController && run.tellsMap && !run.consoleTakesInput)
    } else {
      precondition(run.form?.librariesOnly != nil && run.row(motion: false)!.options.count == 1)
    }
  }

  /// Every set the screen offers is one the session takes: it runs, or it says
  /// that a stand-in file is not what it should be.
  @MainActor static func checkEveryChoiceOpens(runtime: URL) async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("opens \(UUID().uuidString)")
    try fm.createDirectory(at: scratch.appendingPathComponent("linux"), withIntermediateDirectories: true)
    defer { try? fm.removeItem(at: scratch) }
    let file = scratch.appendingPathComponent("file")
    try Data("x".utf8).write(to: file)
    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
    let bundled = BundledImages(firmware: file.path, linuxRoot: scratch.appendingPathComponent("linux").path)
    var asked = 0
    var refused = Set<String>()
    let run = try await RobotRun.open(bundled: bundled)
    let robots = run.form!.robots.count
    for robot in 0..<robots {
      // The sets of lines of the pickers, each with its toggles.
      var sets = [[Any]]()
      try run.setUp { try $0.pickRobot(robot) }
      try run.changeForm("open")
      let lines = run.form!.rows.map(\.options.count)
      var picks: [[Int]] = [[]]
      for count in lines { picks = picks.flatMap { pick in (0..<count).map { pick + [$0] } } }
      var seen = [[Int]]()
      for pick in picks {
        try run.changeForm("open")
        for (row, option) in pick.enumerated() { try run.changeForm(["processor": [row, option]]) }
        // A line may take the other processor with it.
        let form = run.form!
        let taken = form.rows.map(\.selected)
        if seen.contains(taken) { continue }
        seen.append(taken)
        let set: [Any] = [["library_board": false]] + taken.enumerated().map { ["processor": [$0.offset, $0.element]] }
        sets.append(set)
        if form.wholeRobot != nil {
          sets.append(set + [["whole_robot": false]])
          sets.append(set + [["whole_robot": true]])
        }
        if form.libraryBoard != nil || form.wholeRobot != nil {
          sets.append(set + (form.wholeRobot != nil ? [["whole_robot": false]] : []) + [["library_board": true]])
        }
      }
      for set in sets {
        // The bundled MCU image first, then the user's own.
        for own in [false, true] {
          try run.setUp { run in
            for change in set { try run.changeForm(change) }
            for field in run.form!.files {
              if field.file == "mcu_image" {
                try run.give(field.file, own ? file : URL(fileURLWithPath: bundled.firmware!))
              } else if field.file != "boot_directory" && field.file != "kernel" {
                try run.give(field.file, file)
              } else if field.file == "boot_directory" {
                try run.give(field.file, URL(fileURLWithPath: bundled.linuxRoot!))
              }
            }
          }
          run.start(in: scene)
          try await until(within: 60) { !run.launching }
          if let why = run.failure { refused.insert("\(run.robot.value): \(why)") }
          run.stop()
          try await until(within: 60) { !run.running }
          asked += 1
        }
      }
    }
    precondition(asked > robots)
    // What the files are not, never that the session lacks something for the
    // choice, or no reason at all.
    let lacking = [L.errorNoFiles, L.errorNoLibraries, L.errorNoFlash, L.errorNoScene, "unknown field"]
    let foreign = refused.filter { why in why.hasSuffix(": ") || lacking.contains { why.contains($0) } }
    precondition(foreign.isEmpty, "\(foreign.sorted())")
    print("CHOICES_OPEN_OK \(asked) choices, \(refused.count) stopped at a stand-in file")
  }
}
