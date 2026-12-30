// SPDX-License-Identifier: Apache-2.0
import AppKit
import Foundation

/// The parts of the MCU's screens, by the names the library words them under.
enum McuPart: String {
  case card, detail, latest, diagram, dump, registers
}

/// What the window knows of the run and the robot, for the words of the MCU's
/// screens; the run's values the library takes from the session.
struct McuAsk: Encodable {
  var run: UInt64 = 0
  var selection = ""
  var running = false
  var lidar = false, bench = false, emulated = false, motor = false, has_board = false
  var board = [String: String]()
  var core, chip, linux_chip, file: String?
  var ticks_per_turn, sample_hz, bumper_trigger: Double?
  /// The diagram's size, for its texts to be fitted to.
  var width = 0.0, height = 0.0
}

/// A text as it is written: its lines and their size.
struct McuText: Decodable {
  let lines: [String]
  let size: Double
  var said: String { lines.joined(separator: "\n") }
}

/// The advance width of a text of the diagram in the font of its role, as
/// app.h numbers them.
let mcuMeasure: McuMeasure = {
  _, text, size, role in
  guard let text else { return 0 }
  let font: NSFont =
    switch role {
    case 0, 4: .systemFont(ofSize: size, weight: role == 0 ? .semibold : .bold)
    case 2: .monospacedSystemFont(ofSize: size, weight: .semibold)
    case 3, 6: .monospacedSystemFont(ofSize: size, weight: .regular)
    default: .systemFont(ofSize: size)
    }
  return (String(cString: text) as NSString).size(withAttributes: [.font: font]).width
}

/// A named value, nil where none is told.
struct McuLine: Decodable {
  let name: String
  let value: String?
  init(from decoder: Decoder) throws {
    var pair = try decoder.unkeyedContainer()
    name = try pair.decode(String.self)
    value = try pair.decode(String?.self)
  }
}

/// The CPU card, its registers and the count of each channel.
struct McuCard: Decodable {
  struct Row: Decodable, Identifiable {
    let id, name: String
    let value: String?
    init(from decoder: Decoder) throws {
      var row = try decoder.unkeyedContainer()
      id = try row.decode(String.self)
      name = try row.decode(String.self)
      value = try row.decode(String?.self)
    }
  }
  var title = ""
  var rows = [Row]()
  var registers: [McuLine]?
  var counts = [String: String?]()
}

/// The chip and the parts around it.
struct McuDiagram: Decodable {
  struct Node: Decodable, Identifiable {
    let id: String
    let left: Bool
    let peripheral: String
    let title, subtitle, link: String
    let value: String?
    let spoken: String
    let fit: Fit?
  }
  struct Fit: Decodable {
    let height: Double
    let title: McuText
    let subtitle, link: McuText?
    let value: McuText
  }
  struct Chip: Decodable {
    let side, chip: Double
    let name, line, phase: McuText
    let values: [McuText]
  }
  var fit: Chip?
  var line = ""
  var values = [McuLine]()
  var nodes = [Node]()
}

extension RobotRun {
  /// What the window knows for a part of the MCU's screens. What the library
  /// takes from the run for it is followed here, so that a view is built again.
  func mcuAsk(_ part: McuPart, selection: String = "") -> McuAsk {
    var ask = McuAsk(run: shownRun, selection: selection)
    _ = (mcuTransfers, traceGaps, isBench ? bench : nil)
    if part != .latest { ask.running = running }
    if part == .card || part == .detail || part == .diagram { _ = liveLedPwmPct }
    (ask.lidar, ask.bench, ask.emulated) = (hasLidar, isBench, hasBoard && !localMCU)
    (ask.motor, ask.has_board, ask.board) = (motorController, hasBoard, board)
    (ask.core, ask.chip, ask.linux_chip) = (robot.motion?.core, robot.motion?.chip, robot.linux?.chip)
    if part == .card { ask.file = mcuFile }
    // The detail shows the console's last line.
    if part == .detail { _ = mcuLogRevision }
    if part == .diagram, let robot = try? geometry.get() {
      ask.ticks_per_turn = robot.wheels[0].ticksPerRev
      ask.sample_hz = robot.wheels[0].sampleHz
      ask.bumper_trigger = robot.bumperTrigger
    }
    return ask
  }

  private func mcuWords<T: Decodable>(_ type: T.Type, _ part: McuPart, selection: String = "") -> T? {
    AppWords.read(type, part.rawValue, mcuAsk(part, selection: selection), of: handle)
  }

  func mcuCard() -> McuCard { mcuWords(McuCard.self, .card) ?? McuCard() }
  func mcuDiagram(size: CGSize) -> McuDiagram {
    var ask = mcuAsk(.diagram)
    (ask.width, ask.height) = (size.width, size.height)
    let drawn = size == .zero ? nil : AppWords.diagram(McuDiagram.self, ask, measure: mcuMeasure, of: handle)
    return drawn ?? McuDiagram()
  }
  func mcuDetail(_ selection: String) -> [McuLine] {
    mcuWords([McuLine].self, .detail, selection: selection) ?? []
  }
  /// The newest transfers of a row's channels, newest first.
  func mcuLatest(_ selection: String) -> [String] {
    mcuWords([String].self, .latest, selection: selection) ?? []
  }
  /// The registers as the details window (`.dump`) or their own list show them.
  func mcuRegisterText(_ part: McuPart) -> String { mcuWords(String.self, part) ?? "" }
}
