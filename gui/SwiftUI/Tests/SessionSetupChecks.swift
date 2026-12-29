// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The session screen's choices: what each combination asks the engine to run,
/// what is preselected, a robot change and what persists. No image is read and
/// nothing is run.
extension SessionChecks {
  @MainActor static func checkSessionSetup() async throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("setup \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    let full = BundledImages(
      firmware: "/images/flash", linuxRoot: "/images/linux", frameworks: scratch)
    let bare = BundledImages(firmware: nil, linuxRoot: "", frameworks: scratch)
    let empty = BundledImages(firmware: nil, linuxRoot: nil, frameworks: scratch.appendingPathComponent("none"))
    let s50 = RobotChoice.resolve(nil)
    precondition(s50.emulatedBoard && s50.value == "roborock_s50")
    // What the engine offers of the examples beside it: the cleaning demo to
    // both processors of the S50, the whole-robot example to any other.
    let frameworks = RobotCatalog.library!.deletingLastPathComponent()
    let sweep = frameworks.appendingPathComponent(RobotCatalog.examples[0]).path
    let generic = frameworks.appendingPathComponent(RobotCatalog.examples[2])
    precondition(s50.engine?.offered == ["ap": sweep, "mcu": sweep])
    precondition(RobotChoice.all[1].engine?.offered == ["all": generic.path])

    try checkSavedBoardAndRecording(full: full, scratch: scratch)

    // Preselection: the emulated board needs both bundled images.
    var oem = SessionSetup(robot: s50, bundled: full)
    precondition(oem.mcu == .emulated && oem.ap == .emulated && !oem.usesFirmware)
    precondition(oem.file(.mcuImage, full)?.path == "/images/flash" && oem[chosen: .mcuImage] == nil)
    precondition(oem.file(.bootDirectory, full)?.path == "/images/linux" && oem.file(.kernel, full) == nil)
    for images in [bare, BundledImages(firmware: "/images/flash", linuxRoot: nil, frameworks: scratch),
                   BundledImages(firmware: nil, linuxRoot: "/images/linux", frameworks: scratch)] {
      let native = SessionSetup(robot: s50, bundled: images)
      precondition(native.usesFirmware && !native.usesWholeRobot)
      precondition(native.file(.mcuLibrary, images)?.path == sweep)
      precondition(native.file(.navigationLibrary, images)?.path == sweep)
    }

    let scene = URL(fileURLWithPath: "/scene.json")
    func board(_ setup: SessionSetup, _ bundled: BundledImages) throws -> SessionRequest {
      let request = try setup.request(scene: scene, bundled: bundled)
      precondition(request.kind == .board && request.scene == scene && request.robot == "roborock_s50")
      precondition(request.shimDirectory == scratch && request.unicornLibrary?.lastPathComponent == "libunicorn.2.dylib")
      return request
    }
    /// The library of each slot, and the robot.
    func firmware(_ setup: SessionSetup, _ bundled: BundledImages) throws -> ([String: String], String) {
      let request = try setup.request(scene: scene, bundled: bundled)
      precondition(request.kind == .firmware && request.scene == scene && request.seconds == 0)
      return (request.slots.mapValues(\.file.path), request.robot)
    }
    let vendor = SlotFile.vendorImage(URL(fileURLWithPath: "/images/flash"))
    let bundledLinux = SlotFile.bootDirectory(
      URL(fileURLWithPath: "/images/linux", isDirectory: true), kernel: nil)
    let flash = scratch.appendingPathComponent("my flash.bin")
    let kernel = scratch.appendingPathComponent("my kernel")
    let linux = scratch.appendingPathComponent("my linux", isDirectory: true)
    let ap = scratch.appendingPathComponent("my AP.dylib")
    let stm = scratch.appendingPathComponent("my MCU.dylib")

    // Emulated + emulated: bundled, then chosen files.
    var b = try board(oem, full)
    precondition(b.slots == ["ap": bundledLinux, "mcu": vendor] && !b.mapSaving)
    oem[chosen: .kernel] = kernel
    oem[chosen: .mcuImage] = flash
    oem[chosen: .bootDirectory] = linux
    oem.mapSaving = true
    b = try board(oem, full)
    let mine = SlotFile.bootDirectory(linux, kernel: kernel)
    precondition(b.slots == ["ap": mine, "mcu": .image(flash)] && b.mapSaving)
    // Without bundled images everything is chosen.
    b = try board(oem, bare)
    precondition(b.slots == ["ap": mine, "mcu": .image(flash)])

    // Emulated STM32 with a navigation library on the board.
    var mixed = SessionSetup(robot: s50, bundled: full)
    mixed.choose(ap: .library)
    // A register library is the user's own.
    precondition(mixed.refusal(full) == L.errorNoNavLibrary)
    mixed[chosen: .navigationLibrary] = ap
    mixed.mapSaving = true
    b = try board(mixed, full)
    precondition(b.slots == ["ap": .registerLibrary(ap), "mcu": vendor] && !b.mapSaving)

    // MCU library with the emulated R16.
    var library = SessionSetup(robot: s50, bundled: full)
    library.mcu = .library
    precondition(library.refusal(full) == L.errorNoMcuLibrary)
    library[chosen: .mcuLibrary] = stm
    b = try board(library, full)
    precondition(b.slots == ["ap": bundledLinux, "mcu": .registerLibrary(stm)])
    library[chosen: .kernel] = kernel
    b = try board(library, full)
    precondition(
      b.slots["ap"] == .bootDirectory(URL(fileURLWithPath: "/images/linux", isDirectory: true), kernel: kernel)
        && b.slots["mcu"] == .registerLibrary(stm))

    // Libraries: the whole robot's, one for each processor, or on the board.
    var two = SessionSetup(robot: s50, bundled: bare)
    var job = try firmware(two, bare)
    precondition(job.0 == ["ap": sweep, "mcu": sweep] && job.1 == "roborock_s50")
    two.wholeRobot = true
    two[chosen: .robotLibrary] = stm
    job = try firmware(two, bare)
    precondition(job.0 == ["all": stm.path])
    two.wholeRobot = false
    two[chosen: .navigationLibrary] = ap
    two[chosen: .mcuLibrary] = stm
    job = try firmware(two, bare)
    precondition(job.0 == ["ap": ap.path, "mcu": stm.path])
    two.libraryBoard = true
    precondition(two.refusal(bare) != nil)
    two[chosen: .navigationLibrary] = ap
    two[chosen: .mcuLibrary] = stm
    b = try board(two, bare)
    precondition(b.slots == ["ap": .registerLibrary(ap), "mcu": .registerLibrary(stm)])

    // The bench: the STM32 image alone.
    var bench = SessionSetup(robot: s50, bundled: full)
    bench.mcu = .library
    bench.choose(ap: .none)
    precondition(bench.mcu == .emulated && bench.isBench)
    let request = try bench.request(scene: scene, bundled: full)
    precondition(request.kind == .bench && request.slots == ["mcu": vendor])

    // The bench is the emulated MCU alone; choosing a library leaves it.
    bench.choose(mcu: .library)
    precondition(!bench.isBench && bench.effectiveMCU == .library)

    // What cannot start, with the reason.
    var missing = SessionSetup(robot: s50, bundled: bare)
    missing.choose(ap: .emulated)
    precondition(missing.refusal(bare)!.contains("boot directory"))
    missing[chosen: .bootDirectory] = linux
    precondition(missing.refusal(bare) == L.errorNoMcuLibrary)  // With the emulated R16.
    missing.mcu = .emulated
    precondition(missing.refusal(bare)!.contains("flash image"))
    missing.choose(ap: .none)
    precondition(missing.refusal(bare)!.contains("flash image"))
    // The examples lie beside the engine, whatever the bundle holds.
    precondition(SessionSetup(robot: s50, bundled: empty).refusal(empty) == nil)
    precondition(SessionSetup(robot: s50, bundled: full).refusal(full) == nil)

    try checkOneProcessor(full: full, image: flash)
    checkMotorControllerInLibraries(full: full)

    // A robot change: libraries only, and the S50 finds its choices again.
    precondition(RobotChoice.all.map(\.title) == RobotRecord.all.map(\.title) && RobotChoice.all.count >= 3)
    var changed = SessionSetup(robot: s50, bundled: full)
    changed[chosen: .mcuImage] = flash
    for other in RobotChoice.all where !other.emulatedBoard {
      changed.robot = other
      precondition(changed.usesFirmware && !changed.isBench && changed.effectiveAP == .library)
      changed.libraryBoard = true
      precondition(changed.usesFirmware)
      changed.libraryBoard = false
      // The example is the whole robot.
      precondition(changed.usesWholeRobot)
      precondition(changed.refusal(full) == nil && changed.refusal(bare) == nil)
      var job = try firmware(changed, full)
      precondition(job.1 == other.value && Array(job.0.values) == [generic.path])
      var own = changed
      own.wholeRobot = false
      own[chosen: .mcuLibrary] = stm
      own[chosen: .navigationLibrary] = ap
      job = try firmware(own, full)
      precondition(job.0.values.sorted() == (other.motion == nil ? [ap.path] : [ap.path, stm.path].sorted()))
    }
    let pure = RobotChoice.all[1]
    changed.robot = pure
    changed[chosen: .navigationLibrary] = ap
    changed.robot = RobotChoice.all[2]
    precondition(changed[chosen: .navigationLibrary] == nil)
    changed.robot = pure
    precondition(changed[chosen: .navigationLibrary] == ap)
    changed.robot = s50
    precondition(changed.mcu == .emulated && changed.ap == .emulated && changed[chosen: .mcuImage] == flash)

    // The command line's robot: a registry name in any spelling, or a file.
    precondition(RobotChoice.resolve("roborock-s6-pure") == pure)
    precondition(RobotChoice.resolve("roborock-s6-pure").value == "roborock-s6-pure")
    let own = scratch.appendingPathComponent("own.sdf")
    try FileManager.default.copyItem(at: URL(fileURLWithPath: "robots/s50/robot.sdf"), to: own)
    let custom = RobotChoice.resolve(own.path)
    precondition(custom.offered == s50.offered && custom != s50 && custom.value == own.path && custom.title == "own.sdf")

    // A renamed S50 has every choice of the S50: nothing goes by its name.
    let renamed = scratch.appendingPathComponent("renamed.sdf")
    try String(contentsOf: URL(fileURLWithPath: "robots/s50/robot.sdf"), encoding: .utf8)
      .replacingOccurrences(of: "<model name=\"roborock_s50\">", with: "<model name=\"nobody\">")
      .write(to: renamed, atomically: true, encoding: .utf8)
    let nobody = SessionSetup(robot: .resolve(renamed.path), bundled: full)
    precondition(
      nobody.effectiveMCU == .emulated && nobody.effectiveAP == .emulated,
      "a renamed S50 has every choice")

    // Coupled processors are offered alike only, as the engine lists them.
    let tight = scratch.appendingPathComponent("tight.sdf")
    try String(contentsOf: URL(fileURLWithPath: "robots/s50/robot.sdf"), encoding: .utf8)
      .replacingOccurrences(of: "tightly_coupled=\"false\"", with: "tightly_coupled=\"true\"")
      .write(to: tight, atomically: true, encoding: .utf8)
    var coupled = SessionSetup(robot: .resolve(tight.path), bundled: full)
    coupled.choose(ap: .library)
    precondition(coupled.effectiveMCU == .library && coupled.effectiveAP == .library)
    coupled.choose(mcu: .emulated)
    precondition(coupled.effectiveAP == .emulated)

    // Each form of an emulated processor takes its own files, as the engine says.
    var flashed = SessionSetup(robot: s50, bundled: full)
    precondition(flashed.apOptions.count == 3 + 1)  // library, two images, bench
    precondition(flashed.linuxFiles == [.bootDirectory, .kernel] && flashed.offersMapSaving)
    precondition(flashed.mcuFiles == [.mcuImage])
    flashed[chosen: .kernel] = kernel
    flashed.mapSaving = true
    flashed.choose(flashed.apOptions.first { $0.files == [.linuxImage] }!)
    precondition(flashed.linuxFiles == [.linuxImage] && !flashed.offersMapSaving)
    precondition(flashed.flashWarning == nil && flashed.refusal(full)!.contains("flash image"))
    let disk = scratch.appendingPathComponent("my disk.img")
    flashed[chosen: .linuxImage] = disk
    precondition(
      flashed.flashWarning
        == "The robot probably changes this file. Keep a backup of the original image.")
    b = try board(flashed, full)
    precondition(b.slots["ap"] == .flashImage(disk) && !b.mapSaving)
    flashed.choose(flashed.apOptions.first { $0.files.contains(.bootDirectory) }!)
    b = try board(flashed, full)
    precondition(b.slots["ap"] == .bootDirectory(
      URL(fileURLWithPath: "/images/linux", isDirectory: true), kernel: kernel) && b.mapSaving)
    precondition(RobotChoice.all[1].linux?.images.isEmpty == true)

    // One processor that navigates and drives: no MCU to fill, nor its circuits.
    var k10 = try String(contentsOf: URL(fileURLWithPath: "robots/s50/robot.sdf"), encoding: .utf8)
    let from = k10.range(of: "<sim:processors")!.lowerBound
    let to = k10.range(of: "</sim:circuits>")!.upperBound
    k10.replaceSubrange(from..<to, with: """
      <sim:processors tightly_coupled="false">
        <sim:processor name="linux" chip="RK3308" role="both"/>
      </sim:processors>
      """)
    k10 = k10.replacingOccurrences(of: "<sim:board>s50_mainboard</sim:board>", with: "")
    let single = scratch.appendingPathComponent("single.sdf")
    try k10.write(to: single, atomically: true, encoding: .utf8)
    var one = SessionSetup(robot: .resolve(single.path), bundled: full)
    // With one processor the example is that one.
    let example = try firmware(one, full)
    precondition(example.0 == ["linux": generic.path], "\(example.0)")
    one[chosen: .navigationLibrary] = ap
    precondition(!one.offersWholeRobot)
    let singleJob = try firmware(one, full)
    precondition(singleJob.0 == ["linux": ap.path])

    // The run takes the choices between runs and shows them.
    let run = RobotRun(bundled: full)
    precondition(run.hasBoard && run.hasLinux && !run.localMCU && run.mcuFile == "flash")
    var next = run.setup
    next.mcu = .library
    run.apply(next)
    precondition(run.localMCU && run.mcuFile == nil)
    next.choose(ap: .library)
    run.apply(next)
    // Libraries alone name their firmware too, as on Linux and Windows.
    let firmwareFile = run.setup.usesWholeRobot ? SetupFile.robotLibrary : .mcuLibrary
    precondition(!run.hasBoard && !run.hasLinux && run.mcuFile == run.setup.file(firmwareFile, full)?.lastPathComponent)
    next.wholeRobot = false
    next.libraryBoard = true
    run.apply(next)
    precondition(run.hasBoard && !run.hasLinux)
    next.robot = pure
    run.apply(next)
    precondition(run.robot == pure && !run.hasBoard)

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

  /// Every set the screen offers, written as a run writes it, is one the
  /// engine opens. The files are stand-ins: opening reads none.
  @MainActor static func checkEveryChoiceOpens(runtime: URL) throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("opens \(UUID().uuidString)")
    try fm.createDirectory(at: scratch.appendingPathComponent("linux"), withIntermediateDirectories: true)
    defer { try? fm.removeItem(at: scratch) }
    let file = scratch.appendingPathComponent("file")
    try Data("x".utf8).write(to: file)
    let library = try NativeRuntime.open(library: runtime)
    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
    let bundled = BundledImages(
      firmware: file.path, linuxRoot: scratch.appendingPathComponent("linux").path,
      frameworks: runtime.deletingLastPathComponent())
    var opened = 0
    for robot in RobotChoice.all {
      var setups = [SessionSetup]()
      for processors in robot.offered {
        var setup = SessionSetup(robot: robot, bundled: bundled)
        setup.mcu = processors.mcu
        setup.ap = processors.ap
        for option in setup.apOptions where option.source == setup.effectiveAP {
          var chosen = setup
          chosen.choose(option)
          setups.append(chosen)
          if chosen.offersWholeRobot {
            chosen.wholeRobot = false
            setups.append(chosen)
            chosen.wholeRobot = true
            setups.append(chosen)
          }
          chosen.wholeRobot = false
          chosen.libraryBoard = true
          if chosen.offersLibraryBoard { setups.append(chosen) }
        }
      }
      for var setup in setups {
        // The bundled MCU image first, then the user's own.
        for own in [false, true] {
          for slot in setup.mcuFiles + setup.linuxFiles {
            if slot == .mcuImage {
              setup[chosen: slot] = own ? file : nil
            } else if slot != .bootDirectory && slot != .kernel {
              setup[chosen: slot] = file
            }
          }
          let request = try setup.request(scene: scene, bundled: bundled)
          var files = try RunRecording(in: scratch.appendingPathComponent("recordings"))
          defer { files.discard() }
          let configuration = try request.configuration(pace: 1, record: request.kind == .bench ? nil : files)
          do {
            let session = try EngineSession(library, configuration: configuration)
            try session.command(.pace(1))
          } catch {
            preconditionFailure(
              "\(String(decoding: configuration, as: UTF8.self)): \(error.localizedDescription)")
          }
          opened += 1
        }
      }
    }
    precondition(opened > RobotChoice.all.count)
    print("CHOICES_OPEN_OK \(opened) configurations")
  }

  /// A robot with a motor controller has its views whatever runs it; the pins
  /// are analyzed on an emulated board.
  @MainActor static func checkMotorControllerInLibraries(full: BundledImages) {
    let run = RobotRun(bundled: full)
    var libraries = SessionSetup(robot: RobotChoice.resolve("roborock_s50"), bundled: full)
    libraries.choose(ap: .library)
    libraries.choose(mcu: .library)
    run.apply(libraries)
    precondition(run.setup.usesFirmware && run.hasMCUViews && !run.hasAnalyzer && run.mcuFile != nil)
  }

  /// A robot with one processor takes a library or its image, and its run has
  /// none of the views of a motor controller.
  @MainActor static func checkOneProcessor(full: BundledImages, image: URL) throws {
    let k10 = RobotChoice.resolve("switchbot_k10_plus")
    precondition(k10.motion == nil && k10.engine?.buttons == ["start", "dock"])
    precondition(k10.engine?.removable.map(\.id) == ["bin", "cloth", "tank"])
    precondition(k10.engine?.removable.map(\.fitted) == [true, false, false])
    let run = RobotRun(bundled: full)
    var one = SessionSetup(robot: k10, bundled: full)
    precondition(one.usesFirmware)
    run.apply(one)
    precondition(!run.motorController && !run.hasMCUViews && run.tellsMap && !run.consoleTakesInput)
    precondition(run.panelKeys.map(\.id) == ["start", "dock"])
    // Where this computer cannot run the processor, no image is offered.
    if let form = k10.linuxImages.first {
      one.choose(one.apOptions.first { $0.source == .emulated }!)
      precondition(one.linuxFiles == [.linuxImage] && one.flashWarning == nil)
      precondition(one.refusal(full) != nil)
      one[chosen: .linuxImage] = image
      precondition(one.flashWarning == form.warning && form.warning != nil)
      let request = try one.request(scene: image, bundled: full)
      precondition(request.kind == .board && request.slots == [k10.linux!.slot: .flashImage(image)])
      run.apply(one)
      precondition(run.hasBoard && !run.hasMCUViews && run.tellsMap && !run.consoleTakesInput)
    } else {
      precondition(k10.engine?.librariesOnly != nil && one.apOptions.count == 1)
    }
    // A Linux image is a robot's own: another robot is not offered it.
    let first = RobotChoice.all[0]
    let own = image.appendingPathExtension("own")
    var swapped = SessionSetup(robot: first, bundled: full)
    swapped[chosen: .linuxImage] = own
    swapped.robot = k10
    precondition(swapped[chosen: .linuxImage] == nil)
    swapped[chosen: .linuxImage] = image
    swapped.robot = first
    precondition(swapped[chosen: .linuxImage] == own)
    // A form whose needed file the app does not know has no files, and is not offered.
    let decoder = JSONDecoder()
    decoder.keyDecodingStrategy = .convertFromSnakeCase
    let unknown = try decoder.decode(RobotCatalog.Form.self, from: Data(
      #"{"files":["a_new_kind","kernel"],"warning":null,"map_saving":false,"robot_map":false,"console_input":false}"#.utf8))
    precondition(unknown.files.isEmpty)
  }

  /// What "Save paths" keeps comes back as it was, and a chosen recording goes
  /// to the engine with the electrical channels of a board only.
  @MainActor static func checkSavedBoardAndRecording(full: BundledImages, scratch: URL) throws {
    let own = URL(fileURLWithPath: "/own/flash.bin")
    var setup = SessionSetup(robot: .resolve("roborock_s50"), bundled: full)
    setup[chosen: .mcuImage] = own
    let file = scratch.appendingPathComponent("board.json")
    try SavedBoard(setup, scene: URL(fileURLWithPath: "/own/scene.json")).save(to: file)
    let back = try SavedBoard.load(from: file)
    precondition(back.scene?.path == "/own/scene.json")
    precondition(back.setup(bundled: full) == setup, "the saved board is not the one chosen")
    precondition(setup.isBoard)

    let record = scratch.appendingPathComponent("mine.tlm")
    setup.record = record
    setup.recordPower = true
    let scene = URL(fileURLWithPath: "/scene.json")
    let request = try setup.request(scene: scene, bundled: full)
    precondition(request.record == record && request.recordPower)
    var libraries = setup
    libraries.choose(ap: .library)
    libraries.choose(mcu: .library)
    precondition(!libraries.isBoard)
    let plain = try libraries.request(scene: scene, bundled: full)
    precondition(!plain.recordPower)
    var bench = setup
    bench.choose(ap: .none)
    precondition(bench.refusal(full) == L.errorBenchNoRecord)

    let files = try RunRecording(at: record)
    precondition(files.events == scratch.appendingPathComponent("mine.jsonl"))
    precondition((try? RunRecording(at: record)) == nil, "a recording was written over")
  }
}
