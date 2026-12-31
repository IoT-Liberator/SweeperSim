// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// What the app keeps and opens: a broken package, files handed to it, the last
/// session, the scenes that are gone, and what is said before the first run.
extension SessionChecks {
  @MainActor static func checkAppFiles(runtime: URL?) async throws {
    let fm = FileManager.default
    let folder = fm.temporaryDirectory.appendingPathComponent("files-\(UUID().uuidString)")
    try fm.createDirectory(at: folder, withIntermediateDirectories: true)
    defer { try? fm.removeItem(at: folder) }

    // A package without its list of robots, or with a broken one, is said to be.
    let registry = folder.appendingPathComponent("registry.tsv")
    func refused(_ robots: [String]) -> Bool { (try? RobotRecord.load(folder: folder, robots: robots)) == nil }
    precondition(refused(["a"]), "no list")
    try "# only a comment\n".write(to: registry, atomically: true, encoding: .utf8)
    precondition(refused(["a"]) && refused([]), "an empty list")
    try "one\ta\n".write(to: registry, atomically: true, encoding: .utf8)
    precondition(refused(["a"]), "a short line")
    try "1\ta\tb\tc\tTitle\n".write(to: registry, atomically: true, encoding: .utf8)
    precondition(refused(["a", "b"]), "fewer lines than robots")
    let one = try RobotRecord.load(folder: folder, robots: ["a"])
    precondition(one.map(\.title) == ["Title"])

    // A grid whose size does not fit a number is a broken file, not a crash.
    let huge = folder.appendingPathComponent("huge.json")
    try #"{"width": 4000000000, "height": 4000000000, "cell": 0.05, "grid": ""}"#
      .write(to: huge, atomically: true, encoding: .utf8)
    precondition((try? SceneFile.read(from: huge)) == nil)

    precondition(OpenedFile(huge) == .scene(huge))
    let sdf = folder.appendingPathComponent("robot.SDF")
    precondition(OpenedFile(sdf) == .robot(sdf))
    precondition(OpenedFile(folder.appendingPathComponent("a.txt")) == nil)
    precondition(OpenedFile(URL(string: "https://example.org/a.json")!) == nil)

    let keys = PanelKey.all
    precondition(FirstRun.hint(used: false, running: false, keys: keys) == L.sceneFirstRun(key: "A"))
    precondition(FirstRun.hint(used: true, running: false, keys: keys) == nil)
    precondition(FirstRun.hint(used: false, running: true, keys: keys) == nil)
    precondition(FirstRun.hint(used: false, running: false, keys: []) == nil)

    precondition(SharedData.speeds.map(Units.speed) == ["¼×", "½×", "1×", "2×", "4×"])

    // Increased contrast takes a colour further from its window.
    let (light, dark) = (0x0E7A35, 0x32D74B)
    precondition(form(of: light, dark, in: .aqua) == light && form(of: light, dark, in: .darkAqua) == dark)
    precondition(form(of: light, dark, in: .accessibilityHighContrastAqua) == 0x094F22)
    precondition(form(of: light, dark, in: .accessibilityHighContrastDarkAqua) == 0x7AE58A)

    try await checkGoneScenes(in: folder)
    if let runtime {
      try await checkLastSession(in: folder)
      let words = LibraryWords(runtime)!.shell()!
      let version = try String(contentsOfFile: "VERSION", encoding: .utf8).trimmingCharacters(in: .whitespacesAndNewlines)
      precondition(words.guide.hasSuffix("/blob/v\(version)/docs/getting-started.md"), words.guide)
      precondition(words.recording.extension == "tlm" && words.recording.name.hasPrefix("recording-"))
      precondition(words.scan.name == "lidar.csv" && words.transfers.name == "transfers.csv")
    }
    print("APP_FILES_OK broken package, huge grid, opened files, first run, contrast, gone scene, last session, shared names")
  }

  /// A packaged scene is remembered wherever the app lies; a scene that is gone
  /// gives way to the default and is told.
  @MainActor private static func checkGoneScenes(in folder: URL) async throws {
    let fm = FileManager.default
    func bundle(_ name: String) throws -> Bundle {
      let app = folder.appendingPathComponent("\(name).app/Contents")
      let scenes = app.appendingPathComponent("Resources/scenes")
      try fm.createDirectory(at: scenes, withIntermediateDirectories: true)
      try PropertyListSerialization.data(
        fromPropertyList: ["CFBundleIdentifier": "org.iot-liberator.sweepersim.\(name)"], format: .xml, options: 0
      ).write(to: app.appendingPathComponent("Info.plist"))
      try "one.json\ntwo.json\n".write(to: scenes.appendingPathComponent("packaged.txt"), atomically: true, encoding: .utf8)
      for file in ["one.json", "two.json"] {
        try "{}".write(to: scenes.appendingPathComponent(file), atomically: true, encoding: .utf8)
      }
      return Bundle(url: app.deletingLastPathComponent())!
    }
    let suite = "org.iot-liberator.sweepersim.files-checks.\(UUID().uuidString)"
    let defaults = UserDefaults(suiteName: suite)!
    defer { defaults.removePersistentDomain(forName: suite) }
    let before = SceneLibrary(bundle: try bundle("before"), defaults: defaults, environment: [:])
    before.select(before.entries[1].url)
    let moved = SceneLibrary(bundle: try bundle("moved"), defaults: defaults, environment: [:])
    precondition(moved.current?.path.hasSuffix("moved.app/Contents/Resources/scenes/two.json") == true)

    let own = folder.appendingPathComponent("own.json")
    try "{}".write(to: own, atomically: true, encoding: .utf8)
    moved.open(own)
    await moved.refresh?.value
    precondition(moved.gone == nil)
    try fm.removeItem(at: own)
    let after = SceneLibrary(bundle: try bundle("after"), defaults: defaults, environment: [:])
    await after.refresh?.value
    precondition(after.gone?.lastPathComponent == "own.json" && after.current?.lastPathComponent == "one.json")
    after.select(after.entries[1].url)
    precondition(after.gone == nil)
  }

  /// The robot and its files come back; what is gone is named, not opened.
  @MainActor private static func checkLastSession(in folder: URL) async throws {
    let fm = FileManager.default
    var places = AppPlaces.override!
    places.preferences = folder.appendingPathComponent("remembered")
    let scene = URL(fileURLWithPath: "crates/engine/tests/fixtures/room.json").standardizedFileURL
    let bundled = BundledImages(firmware: nil, linuxRoot: nil)
    func open() async throws -> RobotRun { try await RobotRun.open(bundled: bundled, places: places) }
    /// Start what `run` has chosen, and close it, which writes what it keeps.
    func started(_ run: RobotRun) async {
      run.start(in: scene)
      await finish(run)
      run.handle.close()
    }

    let first = try await open()
    precondition(first.robot.value == "roborock_s50", "nothing is remembered yet")
    let library = folder.appendingPathComponent("own.dylib")
    try first.setUp {
      try $0.pickRobot(1)
      try $0.changeForm(["whole_robot": false])
      try $0.give("navigation_library", library)
      try $0.give("mcu_library", library)
    }
    precondition(first.form?.refusal == nil, first.form?.refusal ?? "")
    let other = first.robot
    await started(first)

    let again = try await open()
    precondition(again.robot == other && !again.running)
    try again.changeForm("open")
    precondition(again.field("navigation_library")?.path == library.path)
    precondition(again.field("navigation_library")?.warning == L.errorMissingFile(file: library.path))

    let own = folder.appendingPathComponent("mine.sdf")
    try fm.copyItem(at: RobotRecord.first.description, to: own)
    try again.setUp { try $0.pickRobot(file: own) }
    await started(again)
    try fm.removeItem(at: own)
    let lost = try await open()
    try lost.changeForm("open")
    precondition(lost.form?.goneRobot == L.errorMissingFile(file: own.path), lost.form?.goneRobot ?? "no word")
    precondition(lost.robot.value == "roborock_s50")
    lost.handle.close()
  }
}
