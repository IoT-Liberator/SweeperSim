// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The session screen's choices: what each combination asks the engine to run,
/// what is preselected, a robot change and what persists. No image is read and
/// nothing is run.
extension SessionChecks {
  @MainActor static func checkSessionSetup() throws {
    let fm = FileManager.default
    let scratch = fm.temporaryDirectory.appendingPathComponent("setup \(UUID().uuidString)")
    try fm.createDirectory(at: scratch, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: scratch) }
    for name in [SetupFile.exampleLibrary, SetupFile.exampleBoardAP, SetupFile.exampleAnyRobot] {
      try Data().write(to: scratch.appendingPathComponent(name))
    }
    let full = BundledImages(
      firmware: "/images/flash", linuxRoot: "/images/linux", frameworks: scratch, exampleProfile: 1)
    let bare = BundledImages(firmware: nil, linuxRoot: "", frameworks: scratch, exampleProfile: 1)
    let empty = BundledImages(firmware: nil, linuxRoot: nil, frameworks: scratch.appendingPathComponent("none"))
    let demo = scratch.appendingPathComponent(SetupFile.exampleLibrary)
    let demoAP = scratch.appendingPathComponent(SetupFile.exampleBoardAP)
    let generic = scratch.appendingPathComponent(SetupFile.exampleAnyRobot)
    let s50 = RobotChoice.resolve(nil)
    precondition(s50.emulatedBoard && s50.value == "roborock_s50")

    // Preselection: the emulated board needs both bundled images.
    var oem = SessionSetup(robot: s50, bundled: full)
    precondition(oem.mcu == .emulated && oem.ap == .emulated && !oem.usesSIL)
    precondition(oem.file(.mcuImage, full)?.path == "/images/flash" && oem[chosen: .mcuImage] == nil)
    precondition(oem.file(.bootDirectory, full)?.path == "/images/linux" && oem.file(.kernel, full) == nil)
    for images in [bare, BundledImages(firmware: "/images/flash", linuxRoot: nil, frameworks: scratch, exampleProfile: 1),
                   BundledImages(firmware: nil, linuxRoot: "/images/linux", frameworks: scratch, exampleProfile: 1)] {
      let native = SessionSetup(robot: s50, bundled: images)
      precondition(native.usesSIL && native.file(.mcuLibrary, images) == demo)
      precondition(native.file(.navigationLibrary, images) == demo)
    }

    func board(_ setup: SessionSetup, _ bundled: BundledImages) throws -> NativeRuntime.Board {
      guard case .board(let b) = try setup.job(scene: "scene", bundled: bundled)
      else { preconditionFailure("not a board job") }
      precondition(b.sceneCommand == "scene" && b.robot == "roborock_s50" && b.kernel == nil)
      precondition(b.shimDirectory == scratch.path && b.unicornLibrary.hasSuffix("/libunicorn.2.dylib"))
      return b
    }
    func plugins(_ setup: SessionSetup, _ bundled: BundledImages) throws -> (String?, String, String?) {
      guard case .plugins(let mcu, let nav, let scene, let seconds, let robot) =
        try setup.job(scene: "scene", bundled: bundled)
      else { preconditionFailure("not a SIL job") }
      precondition(scene == "scene" && seconds == 0)
      return (mcu, nav, robot)
    }
    let flash = scratch.appendingPathComponent("my flash.bin")
    let kernel = scratch.appendingPathComponent("my kernel")
    let linux = scratch.appendingPathComponent("my linux", isDirectory: true)
    let ap = scratch.appendingPathComponent("my AP.dylib")
    let stm = scratch.appendingPathComponent("my MCU.dylib")

    // Emulated + emulated: bundled, then chosen files.
    var b = try board(oem, full)
    precondition(b.ap == nil && b.mcu == nil && b.firmware == "/images/flash" && b.root == "/images/linux")
    oem[chosen: .kernel] = kernel
    oem[chosen: .mcuImage] = flash
    oem[chosen: .bootDirectory] = linux
    oem.mapSaving = true
    b = try board(oem, full)
    precondition(b.ap == .image(kernel) && b.mcu == .image(flash) && b.root == linux.path && b.mapSaving)
    // Without bundled images everything is chosen.
    b = try board(oem, bare)
    precondition(b.mcu == .image(flash) && b.firmware == "" && b.root == linux.path)

    // Emulated STM32 with a navigation library on the board.
    var mixed = SessionSetup(robot: s50, bundled: full)
    mixed.choose(ap: .library)
    b = try board(mixed, full)
    precondition(b.ap == .library(demoAP) && b.mcu == nil && b.firmware == "/images/flash" && !b.mapSaving)
    mixed[chosen: .navigationLibrary] = ap
    mixed.mapSaving = true
    b = try board(mixed, full)
    precondition(b.ap == .library(ap) && !b.mapSaving)

    // MCU library with the emulated R16.
    var library = SessionSetup(robot: s50, bundled: full)
    library.mcu = .library
    b = try board(library, full)
    precondition(b.ap == nil && b.mcu == .library(demo) && b.root == "/images/linux")
    library[chosen: .mcuLibrary] = stm
    library[chosen: .kernel] = kernel
    b = try board(library, full)
    precondition(b.ap == .image(kernel) && b.mcu == .library(stm))

    // Two libraries: SIL, or on the board; each keeps its own files.
    var two = SessionSetup(robot: s50, bundled: bare)
    var sil = try plugins(two, bare)
    precondition(sil.0 == demo.path && sil.1 == demo.path && sil.2 == "roborock_s50")
    two[chosen: .navigationLibrary] = ap
    two[chosen: .mcuLibrary] = stm
    sil = try plugins(two, bare)
    precondition(sil.0 == stm.path && sil.1 == ap.path)
    two.libraryBoard = true
    b = try board(two, bare)
    precondition(b.ap == .library(demoAP) && b.mcu == .library(demo) && b.root == "" && b.firmware == "")

    // The bench: the STM32 image alone.
    var bench = SessionSetup(robot: s50, bundled: full)
    bench.mcu = .library
    bench.choose(ap: .none)
    precondition(bench.mcu == .emulated && bench.isBench)
    var read = [URL]()
    guard case .bench(let image, let ram, _) = try bench.job(
      scene: "scene", bundled: full, read: { read.append($0); return Data([1, 2]) })
    else { preconditionFailure("not a bench job") }
    precondition(image == Data([1, 2]) && ram == 64 && read.map(\.path) == ["/images/flash"])

    // The bench is the emulated MCU alone; choosing a library leaves it.
    bench.choose(mcu: .library)
    precondition(!bench.isBench && bench.effectiveMCU == .library)

    // What cannot start, with the reason.
    var missing = SessionSetup(robot: s50, bundled: bare)
    missing.choose(ap: .emulated)
    precondition(missing.refusal(bare)!.contains("boot directory"))
    missing[chosen: .bootDirectory] = linux
    precondition(missing.refusal(bare) == nil)  // MCU library, emulated R16.
    missing.mcu = .emulated
    precondition(missing.refusal(bare)!.contains("flash image"))
    missing.choose(ap: .none)
    precondition(missing.refusal(bare)!.contains("flash image"))
    precondition(SessionSetup(robot: s50, bundled: empty).refusal(empty)!.contains("MCU library"))
    precondition(SessionSetup(robot: s50, bundled: full).refusal(full) == nil)

    // A robot change: libraries only, and the S50 finds its choices again.
    precondition(RobotChoice.all.map(\.title) == RobotRecord.all.map(\.title) && RobotChoice.all.count >= 3)
    var changed = SessionSetup(robot: s50, bundled: full)
    changed[chosen: .mcuImage] = flash
    for other in RobotChoice.all where !other.emulatedBoard {
      changed.robot = other
      precondition(changed.usesSIL && !changed.isBench && changed.effectiveAP == .library)
      changed.libraryBoard = true
      precondition(changed.usesSIL)
      changed.libraryBoard = false
      // The example without a firmware profile, in both slots.
      precondition(changed.refusal(full) == nil && changed.refusal(bare) == nil)
      var job = try plugins(changed, full)
      precondition(job.0 == generic.path && job.1 == generic.path && job.2 == other.value)
      var own = changed
      own[chosen: .mcuLibrary] = stm
      own[chosen: .navigationLibrary] = ap
      job = try plugins(own, full)
      precondition(job.0 == stm.path && job.1 == ap.path)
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
    precondition(b.linuxImage == disk.path && b.root == "" && b.ap == nil && !b.mapSaving)
    flashed.choose(flashed.apOptions.first { $0.files.contains(.bootDirectory) }!)
    b = try board(flashed, full)
    precondition(b.linuxImage == nil && b.ap == .image(kernel) && b.mapSaving)
    precondition(RobotChoice.all[1].linux?.images.isEmpty == true)

    // One processor that navigates and drives: no MCU to fill, and the
    // bundled example does not take its role.
    var k10 = try String(contentsOf: URL(fileURLWithPath: "robots/s50/robot.sdf"), encoding: .utf8)
    let from = k10.range(of: "<sim:processors")!.lowerBound
    let to = k10.range(of: "</sim:processors>")!.upperBound
    k10.replaceSubrange(from..<to, with: """
      <sim:processors tightly_coupled="false">
        <sim:processor name="linux" chip="RK3308" role="both"/>
      </sim:processors>
      """)
    k10 = k10.replacingOccurrences(of: "<sim:board>s50_mainboard</sim:board>", with: "")
    let single = scratch.appendingPathComponent("single.sdf")
    try k10.write(to: single, atomically: true, encoding: .utf8)
    var one = SessionSetup(robot: .resolve(single.path), bundled: full)
    precondition(one.refusal(full) == "Choose a navigation library.", one.refusal(full) ?? "starts")
    one[chosen: .navigationLibrary] = ap
    let single_job = try plugins(one, full)
    precondition(single_job.0 == nil && single_job.1 == ap.path)

    // The run takes the choices between runs and shows them.
    let run = LinuxRun(bundled: full)
    precondition(run.hasBoard && run.hasLinux && !run.localMCU && run.mcuFile == "flash")
    var next = run.setup
    next.mcu = .library
    run.apply(next)
    precondition(run.localMCU && run.mcuFile == SetupFile.exampleLibrary)
    next.choose(ap: .library)
    run.apply(next)
    precondition(!run.hasBoard && !run.hasLinux && run.mcuFile == nil)
    next.libraryBoard = true
    run.apply(next)
    precondition(run.hasBoard && !run.hasLinux)
    next.robot = pure
    run.apply(next)
    precondition(run.robot == pure && !run.hasBoard)

    // Houses: recognised by path, the scene choice being the library's alone.
    let resources = scratch.appendingPathComponent("Resources", isDirectory: true)
    for path in ["scenes/default/house.json", "scenes/example/room.json"] {
      let file = resources.appendingPathComponent(path)
      try fm.createDirectory(at: file.deletingLastPathComponent(), withIntermediateDirectories: true)
      try Data("{}".utf8).write(to: file)
    }
    let standard = House.standard.url(resources: resources)!
    let room = House.smallRoom.url(resources: resources)!
    precondition(House.of(standard, resources: resources) == .standard)
    precondition(House.of(room, resources: resources) == .smallRoom)
    precondition(House.of(own, resources: resources) == .other && House.other.url() == nil)
    // Without a bundled copy, the checkout's.
    precondition(House.smallRoom.url(resources: nil)!.path.hasSuffix("examples/native-firmware/scenes/room.json"))

    // Persistence: a house picked here is remembered as any opened scene.
    let suite = "org.iotliberator.sweepersim.setup-checks.\(UUID().uuidString)"
    let defaults = UserDefaults(suiteName: suite)!
    defer { defaults.removePersistentDomain(forName: suite) }
    func reopened() -> SceneLibrary {
      SceneLibrary(bundle: Bundle(for: SceneLibrary.self), defaults: defaults,
                   environment: ["SWEEPERSIM_SCENE": standard.path])
    }
    let scenes = reopened()
    precondition(scenes.current?.path == standard.path)
    scenes.open(room)
    precondition(reopened().current?.path == room.path)
    scenes.open(standard)
    precondition(reopened().current?.path == standard.path)
    print("SESSION_SETUP_OK preselection, every combination's job, refusals, robot change, houses, persistence")
  }
}
