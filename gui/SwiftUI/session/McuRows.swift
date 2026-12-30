// SPDX-License-Identifier: Apache-2.0
import AppKit
import Foundation

/// The parts of the MCU's screens that the app's library words.
enum McuPart: String {
  case card, detail, latest, diagram, dump, registers
}

/// A transfer as words.h takes it: tick, channel, value and reply.
struct McuEvent: Equatable, Sendable {
  var tick: UInt64 = 0, channel: UInt64 = 0, a: UInt64 = 0, b: UInt64 = 0
}

/// What a part is worded from.
struct McuInput {
  struct Facts: Encodable {
    var board = [String: String]()
    var registers = [String: UInt64]()
    var core, chip, linux_chip, file, line: String?
    var ticks_per_turn, sample_hz, bumper_trigger: Double?
    var key_event: [UInt64]?
    var phase: String?
  }
  var part: McuPart
  var selection = ""
  var live: sweepersim_live_v1?
  var bench: BenchState?
  var facts = Facts()
  /// Transfers by channel number.
  var counts = [UInt64](repeating: 0, count: 13)
  var events = [McuEvent]()
  var lamp: Double?
  var flags: UInt32 = 0
  /// The diagram's size, for its texts to be fitted to; zero: not asked.
  var size = CGSize.zero
}

/// A text as it is written: its lines and their size.
struct McuText: Decodable {
  let lines: [String]
  let size: Double
  var said: String { lines.joined(separator: "\n") }
}

/// The advance width of a text of the diagram in the font of its role, as
/// words.h numbers them.
let mcuMeasure: @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<CChar>?, Double, UInt32) -> Double = {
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
  /// What a part of the MCU's screens is worded from, with the robot's latest
  /// live `sample`. Only what the part says is read, so that a view follows no
  /// more than that.
  func mcuInput(_ part: McuPart, selection: String = "", sample: sweepersim_live_v1?) -> McuInput {
    var input = McuInput(part: part, selection: selection, live: sample, bench: isBench ? bench : nil)
    input.facts.board = board
    input.facts.registers = input.bench?.registers ?? [:]
    input.facts.core = robot.motion?.core
    input.facts.chip = robot.motion?.chip
    let counted = part == .card || part == .detail || part == .diagram
    if counted, let key = transfers(.keys, upTo: .max, limit: 1).rows.last {
      input.facts.key_event = [UInt64(key.tick), UInt64(key.a)]
    }
    input.facts.linux_chip = robot.linux?.chip
    input.facts.phase = isBench ? L.mcuAlone : L.mcuInStep
    if part == .card { input.facts.file = mcuFile }
    if part == .detail { input.facts.line = mcuLog.last }
    if part == .diagram, let robot = try? geometry.get() {
      input.facts.ticks_per_turn = robot.wheels[0].ticksPerRev
      input.facts.sample_hz = robot.wheels[0].sampleHz
      input.facts.bumper_trigger = robot.bumperTrigger
    }
    if counted {
      _ = mcuTransfers
      input.counts = transferCounts
      input.lamp = liveLedPwmPct
    }
    if part == .latest {
      input.events = Channel.allCases.flatMap { channel in
        transfers(channel, upTo: .max, limit: 8).rows.map {
          McuEvent(tick: $0.tick, channel: UInt64($0.channel.rawValue), a: UInt64($0.a), b: UInt64($0.b))
        }
      }
    }
    let flags: [(Bool, UInt32)] = [
      (hasLidar, SWEEPERSIM_WORDS_LIDAR), (isBench, SWEEPERSIM_WORDS_BENCH),
      (hasBoard && !localMCU, SWEEPERSIM_WORDS_EMULATED), (motorController, SWEEPERSIM_WORDS_MOTOR),
      (hasBoard, SWEEPERSIM_WORDS_MCU_RUN), (hasBoard && !isBench, SWEEPERSIM_WORDS_LINUX_RUN),
      (part != .latest && (running || mcuTransfers > 0), SWEEPERSIM_WORDS_TRACED),
      (!traceGaps.isEmpty, SWEEPERSIM_WORDS_GAPS),
    ]
    input.flags = flags.reduce(0) { $1.0 ? $0 | $1.1 : $0 }
    return input
  }

  func mcuCard(sample: sweepersim_live_v1?) -> McuCard {
    FinishedRows.bundled?.mcu(McuCard.self, mcuInput(.card, sample: sample)) ?? McuCard()
  }
  func mcuDiagram(sample: sweepersim_live_v1?, size: CGSize) -> McuDiagram {
    var input = mcuInput(.diagram, sample: sample)
    input.size = size
    return FinishedRows.bundled?.mcu(McuDiagram.self, input) ?? McuDiagram()
  }
  func mcuDetail(_ selection: String, sample: sweepersim_live_v1?) -> [McuLine] {
    FinishedRows.bundled?.mcu([McuLine].self, mcuInput(.detail, selection: selection, sample: sample)) ?? []
  }
  /// The newest transfers of a row's channels, newest first.
  func mcuLatest(_ selection: String) -> [String] {
    FinishedRows.bundled?.mcu([String].self, mcuInput(.latest, selection: selection, sample: nil)) ?? []
  }
  /// The registers as the details window (`.dump`) or their own list show them.
  func mcuRegisterText(_ part: McuPart) -> String {
    FinishedRows.bundled?.mcu(String.self, mcuInput(part, sample: nil)) ?? ""
  }
}
