// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One line of `robots/registry.tsv`, completed from the engine's catalog.
struct RobotRecord {
  let id: UInt32
  /// The directory under `robots/`.
  let directory: String
  let title: String
  /// The SDF model name.
  let name: String

  /// The app carries a copy of the list in `Resources/robots`; the build
  /// tools and the checks run from the project root.
  static let folder: URL = {
    if let bundled = Bundle.main.resourceURL?.appendingPathComponent("robots", isDirectory: true),
      FileManager.default.fileExists(atPath: bundled.appendingPathComponent("registry.tsv").path) {
      return bundled
    }
    return URL(fileURLWithPath: "robots", isDirectory: true)
  }()

  /// The description, beside which the robot's mesh files lie.
  var description: URL { Self.folder.appendingPathComponent(directory + "/robot.sdf") }

  /// The line `--robot value` names, in any spelling; nil for a file.
  static func named(_ value: String) -> RobotRecord? {
    all.first { RobotCatalog.key($0.name) == RobotCatalog.key(value) }
  }

  /// What a caller that names no robot gets.
  static var first: RobotRecord { all[0] }

  /// The list, read once; why it cannot be, for the window to say.
  static let read: Result<[RobotRecord], Error> = Result {
    try load(folder: folder, robots: RobotCatalog.builtIn.get().map(\.name))
  }
  /// Empty only where `read` failed, which the app's start shows instead of
  /// going on.
  static var all: [RobotRecord] { (try? read.get()) ?? [] }

  /// The list in `folder`, its lines named by `robots`, which the engine lists
  /// in the registry's order. A package without it, or with one that does not
  /// match, is incomplete.
  static func load(folder: URL, robots: [String]) throws -> [RobotRecord] {
    let broken = RobotCatalog.Failure(errorDescription: L.errorIncompleteApp)
    guard let list = try? String(contentsOf: folder.appendingPathComponent("registry.tsv"), encoding: .utf8)
    else { throw broken }
    let lines = list.split(whereSeparator: \.isNewline).filter { !$0.hasPrefix("#") }
    guard !lines.isEmpty, lines.count == robots.count else { throw broken }
    return try zip(lines, robots).map { line, name in
      let fields = line.split(separator: "\t").map(String.init)
      guard fields.count == 5, let id = UInt32(fields[0]) else { throw broken }
      return RobotRecord(id: id, directory: fields[1], title: fields[4], name: name)
    }
  }
}
