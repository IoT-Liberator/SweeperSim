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

  /// What a caller that names no robot gets.
  static var first: RobotRecord { all[0] }

  static let all: [RobotRecord] = {
    guard let list = try? String(contentsOf: folder.appendingPathComponent("registry.tsv"), encoding: .utf8)
    else { fatalError("Missing robots/registry.tsv") }
    guard let robots = try? RobotCatalog.builtIn.get() else { fatalError("The engine lists no robots") }
    let lines = list.split(whereSeparator: \.isNewline).filter { !$0.hasPrefix("#") }
    // The catalog lists the robots in the order of the registry.
    return zip(lines, robots).map { line, robot in
      let fields = line.split(separator: "\t").map(String.init)
      guard fields.count == 5, let id = UInt32(fields[0]) else { fatalError("Bad robot list entry: \(line)") }
      return RobotRecord(id: id, directory: fields[1], title: fields[4], name: robot.name)
    }
  }()
}
