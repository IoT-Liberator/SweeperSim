// SPDX-License-Identifier: Apache-2.0
import Foundation

/// A robot of `robots/registry.tsv`, or a description of the user's own.
struct RobotChoice: Hashable {
  /// What the engine is given: a model name, or what `--robot` said.
  let value: String
  /// The SDF model name.
  let model: String
  let title: String
  /// The description's file, beside which its mesh files lie.
  let description: URL
  /// What the engine lists for it; nil when its description cannot be read.
  let engine: RobotCatalog.Robot?
  /// The description of the user's own, nil for a built-in robot.
  private(set) var file: String?
  /// What makes two choices the same robot.
  private let key: String

  private init(_ record: RobotRecord, value: String? = nil, listed: [RobotCatalog.Robot]) {
    self.value = value ?? record.name
    model = record.name
    title = record.title
    description = record.description
    engine = listed.first { $0.name == record.name }
    key = record.name
  }

  /// A description of the user's own.
  private init(file value: String) {
    self.value = value
    file = value
    let listed = try? RobotCatalog.robot(value)
    engine = listed
    model = listed?.name ?? value
    description = URL(fileURLWithPath: value)
    title = URL(fileURLWithPath: value).lastPathComponent
    key = value
  }

  /// The navigating processor, and the one that only drives, if there is one.
  var linux: RobotCatalog.Processor? { engine?.processors.first { $0.role != "motion" } }
  var motion: RobotCatalog.Processor? { engine?.processors.first { $0.role == "motion" } }

  private static func listed() -> [RobotCatalog.Robot] {
    (try? RobotCatalog.builtIn.get()) ?? []
  }

  static var all: [RobotChoice] {
    let listed = listed()
    return RobotRecord.all.map { RobotChoice($0, listed: listed) }
  }

  /// The robot that `--robot value` selects: a registry name in any spelling,
  /// else a description's file, which is read unless it was.
  static func resolve(_ value: String) -> RobotChoice {
    if let record = RobotRecord.all.first(where: { RobotCatalog.key($0.name) == RobotCatalog.key(value) }) {
      return RobotChoice(record, value: value, listed: listed())
    }
    return RobotChoice(file: value)
  }

  static func == (a: RobotChoice, b: RobotChoice) -> Bool { a.key == b.key }
  func hash(into hasher: inout Hasher) { hasher.combine(key) }
}
