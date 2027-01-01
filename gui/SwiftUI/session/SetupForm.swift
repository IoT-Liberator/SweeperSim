// SPDX-License-Identifier: Apache-2.0
import Foundation

// The session screen and the choices for the next run, as the app's library
// says them (`app.h`: "form" and "chosen"). The rules are there.

/// What the app bundle brings: the images recorded at build time.
struct BundledImages: Equatable, Sendable {
  var firmware: String?
  var linuxRoot: String?
  init(firmware: String?, linuxRoot: String?) {
    self.firmware = firmware.flatMap { $0.isEmpty ? nil : $0 }
    self.linuxRoot = linuxRoot.flatMap { $0.isEmpty ? nil : $0 }
  }

  init(bundle: Bundle) {
    self.init(
      firmware: bundle.object(forInfoDictionaryKey: "FirmwareReference") as? String,
      linuxRoot: bundle.object(forInfoDictionaryKey: "AllwinnerR16LinuxRoot") as? String)
  }
}

/// What the window asks of the choices for the next run.
struct RunChoice: Decodable, Equatable {
  /// What `--robot` takes.
  let robot: String
  /// On the emulated board or the bench; else firmware libraries run.
  let board: Bool
  /// The board's Linux side is emulated.
  let linux: Bool
  /// The motor controller alone, driven by hand.
  let bench: Bool
  /// A library stands in the motor controller's place on the board.
  let localMcu: Bool
  let motorController, logicAnalyzer, robotMap, consoleInput: Bool
  /// The name of the motor controller's file.
  let mcuFile: String?
  /// The electrical channels are recorded too.
  let power: Bool
  /// Counts the choices that differ from the ones before.
  let revision: UInt64

  private enum CodingKeys: String, CodingKey {
    case robot, board, linux, bench, power, revision
    case localMcu = "local_mcu"
    case motorController = "motor_controller"
    case logicAnalyzer = "logic_analyzer"
    case robotMap = "robot_map"
    case consoleInput = "console_input"
    case mcuFile = "mcu_file"
  }
}

/// The draft of the session screen, as it is to be drawn.
struct SetupForm: Decodable, Equatable {
  /// One processor's picker.
  struct Row: Decodable, Equatable {
    let motion: Bool
    let title: String
    let options: [String]
    let selected: Int
  }
  /// One file, under the picker of row `row`.
  struct Field: Decodable, Equatable, Identifiable {
    let file, title: String
    let row: Int
    /// What the field holds, and what it shows for that.
    let path, value: String
    let warning: String?
    /// The button that puts the field back.
    let back: String?
    let directory, library: Bool
    var id: String { file }
  }

  /// The Linux chip's ID, shown hidden.
  struct ChipId: Decodable, Equatable {
    let text, note: String
    let wrong: Bool
    /// Set while the disk has not been read for the chosen image.
    let unread: String?
  }

  /// How the processor is run, where it can be run more than one way.
  struct Cpu: Decodable, Equatable {
    let title, help: String
    let options: [String]
    let selected: Int
    /// Why a way is not listed.
    let refused: String?
  }

  let cpu: Cpu?
  /// Nil where the robot's chip takes no ID.
  let chipId: ChipId?
  let robots: [String]
  let robot: Int
  let goneRobot, librariesOnly: String?
  let rows: [Row]
  let files: [Field]
  /// Nil where the toggle is not offered.
  let wholeRobot, mapSaving, libraryBoard: Bool?
  let board, bench: Bool
  /// The new telemetry file, or empty.
  let record: String
  let power: Bool
  /// Why a run cannot start.
  let refusal: String?

  private enum CodingKeys: String, CodingKey {
    case robots, robot, rows, files, cpu, board, bench, record, power, refusal
    case chipId = "chip_id"
    case goneRobot = "gone_robot"
    case librariesOnly = "libraries_only"
    case wholeRobot = "whole_robot"
    case mapSaving = "map_saving"
    case libraryBoard = "library_board"
  }
}
