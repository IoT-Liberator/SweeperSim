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
      let words = FinishedRows(runtime)!.shell()!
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
    let bundled = BundledImages(firmware: nil, linuxRoot: nil, frameworks: nil)
    let kept = folder.appendingPathComponent("last-session.json")
    precondition(LastSession.read(from: kept) == nil)

    let other = RobotChoice.all[1]
    let library = folder.appendingPathComponent("own.dylib")
    var setup = SessionSetup(robot: other, bundled: bundled)
    setup[chosen: .mcuLibrary] = library
    await LastSession.keep(setup, in: kept).value
    let again = LastSession.read(from: kept)!.setup(bundled: bundled)!
    precondition(again.robot == other && again[chosen: .mcuLibrary] == library)
    precondition(LastSession.gone([library.path, kept.path]) == [library.path])

    let own = folder.appendingPathComponent("mine.sdf")
    try fm.copyItem(at: RobotRecord.first.description, to: own)
    await LastSession.keep(SessionSetup(robot: .resolve(own.path), bundled: bundled), in: kept).value
    try fm.removeItem(at: own)
    let lost = LastSession.read(from: kept)!
    precondition(lost.goneRobot == own.path && lost.setup(bundled: bundled) == nil)
  }
}
