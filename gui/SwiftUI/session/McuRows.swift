// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The parts of the MCU's screens that the app's library words.
enum McuPart: String {
  case card, detail, latest, diagram, dump, registers
}

/// What a part is worded from.
struct McuInput {
  struct Facts: Encodable {
    var board = [String: String]()
    var registers = [String: UInt64]()
    var core, chip, linux_chip, file, line: String?
    var ticks_per_turn, sample_hz, bumper_trigger: Double?
  }
  var part: McuPart
  var selection = ""
  var live: sweepersim_live_v1?
  var bench: BenchState?
  var facts = Facts()
  /// Transfers by channel number.
  var counts = [UInt64](repeating: 0, count: 13)
  var events = [TraceLibrary.Row]()
  var lamp: Double?
  var flags: UInt32 = 0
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
  }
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
    input.facts.linux_chip = robot.linux?.chip
    if part == .card { input.facts.file = mcuFile }
    if part == .detail { input.facts.line = mcuLog.last }
    if part == .diagram, let robot = try? geometry.get() {
      input.facts.ticks_per_turn = robot.wheels[0].ticksPerRev
      input.facts.sample_hz = robot.wheels[0].sampleHz
      input.facts.bumper_trigger = robot.bumperTrigger
    }
    if part == .card || part == .detail || part == .diagram {
      for (channel, count) in mcuRecording.counted { input.counts[channel.rawValue] = UInt64(count) }
      input.lamp = liveLedPwmPct
    }
    if part == .latest {
      input.events = Channel.allCases.flatMap { channel in
        transfers(channel, upTo: .max, limit: 8).rows.map {
          TraceLibrary.Row(tick: $0.tick, channel: UInt64($0.channel.rawValue), a: UInt64($0.a), b: UInt64($0.b))
        }
      }
    }
    let flags: [(Bool, UInt32)] = [
      (hasLidar, SWEEPERSIM_WORDS_LIDAR), (isBench, SWEEPERSIM_WORDS_BENCH),
      (hasBoard && !localMCU, SWEEPERSIM_WORDS_EMULATED), (motorController, SWEEPERSIM_WORDS_MOTOR),
      (hasBoard, SWEEPERSIM_WORDS_MCU_RUN), (hasBoard && !isBench, SWEEPERSIM_WORDS_LINUX_RUN),
      (hasLinux, SWEEPERSIM_WORDS_LINUX), (part != .latest && (running || mcuTransfers > 0), SWEEPERSIM_WORDS_TRACED),
      (!traceGaps.isEmpty, SWEEPERSIM_WORDS_GAPS),
    ]
    input.flags = flags.reduce(0) { $1.0 ? $0 | $1.1 : $0 }
    return input
  }

  func mcuCard(sample: sweepersim_live_v1?) -> McuCard {
    FinishedRows.bundled?.mcu(McuCard.self, mcuInput(.card, sample: sample)) ?? McuCard()
  }
  func mcuDiagram(sample: sweepersim_live_v1?) -> McuDiagram {
    FinishedRows.bundled?.mcu(McuDiagram.self, mcuInput(.diagram, sample: sample)) ?? McuDiagram()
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
