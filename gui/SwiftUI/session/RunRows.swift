// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The run as the sync chip, the status bar and the counters are worded from
/// it, by the app's library.
struct RunInput: Encodable {
  var bench = false, board = false, motor = false, running = false, paused = false, lagging = false
  /// The speed asked for, 0 for as fast as it goes, and the one reached.
  var asked = 1.0
  var reached, gap_ms, seconds, led: Double?
  var tick: UInt64?
  var clock: String?
  var counters = [String: UInt64]()
}

struct RunRows: Decodable {
  struct Chip: Decodable {
    struct Mark: Decodable, Identifiable {
      let name: String
      /// "ok", "lagging" or "idle"; nil for a processor that is not there.
      let mark: String?
      var id: String { name }
    }
    var marks = [Mark]()
    var note, speed, offset: String?
    var spoken = ""
    var lagging: Bool { marks.contains { $0.mark == "lagging" } }
  }
  var chip = Chip()
  var time, tick, modelled: String?
  var mode = ""
  var counted = [String: String]()
}

/// The robot's map as the app has read it, for its words.
struct MapInput: Encodable {
  var bench = false, told = true, running = false
  var status: UInt32?
  var why = ""
  var width = 0, height = 0, walls = 0, path = 0, pairs = 0
  var cell = 0.0
  var rooms: Int?
  var time: Double?
  var fit, pose: [Double]?
}

struct MapRows: Decodable {
  var state, orientation: String?
  var line = "", summary = "", alignment = "", description = ""
}

extension RobotRun {
  /// What the status bar and the sync chip say, with the robot's latest live
  /// `sample` for the tick.
  func words(sample: sweepersim_live_v1? = nil) -> RunRows {
    var input = RunInput()
    (input.bench, input.board, input.motor) = (isBench, hasBoard, motorController)
    (input.running, input.paused, input.lagging) = (running, paused, syncLagging == true)
    (input.asked, input.reached, input.gap_ms) = (askedSpeed, effectiveSpeed, syncGapMs)
    input.seconds = virtualSeconds
    input.tick = isBench ? bench?.ticks : sample.map { mcuTicks(ns: $0.ns) }
    input.clock = board["clock"]
    return AppWords.read(RunRows.self, "sync", input) ?? RunRows()
  }

  /// The counters of an emulated board, with what its drawings say beside them.
  var counted: [String: String] {
    var input = RunInput()
    (input.board, input.lagging) = (hasBoard, syncLagging == true)
    (input.gap_ms, input.led, input.counters) = (syncGapMs, liveLedPwmPct, counters)
    return AppWords.read(RunRows.self, "sync", input)?.counted ?? [:]
  }
}

extension RobotMapModel {
  /// The map in words. `told` says whether the run tells the robot's map.
  func words(running: Bool, bench: Bool = false, told: Bool = true) -> MapRows {
    var input = MapInput()
    (input.bench, input.told, input.running) = (bench, told, running)
    switch status {
    case nil: input.status = nil
    case .ok?: input.status = SWEEPERSIM_MAP_OK
    case .empty?: input.status = SWEEPERSIM_MAP_EMPTY
    case RobotMapStatus.none?: input.status = SWEEPERSIM_MAP_NONE
    case .unreadable(let reason)?: (input.status, input.why) = (SWEEPERSIM_MAP_UNREADABLE, reason)
    }
    if unplaced { input.why = "unplaced" }
    if let grid {
      (input.width, input.height, input.walls, input.cell) = (grid.width, grid.height, grid.walls, grid.cellMM / 1000)
    }
    (input.rooms, input.path, input.time, input.pairs) = (rooms?.labels.count, path.count, time, pairCount)
    input.fit = fit.map { [$0.rms, $0.peak, $0.rotation] }
    input.pose = pose.flatMap { $0.valid ? [$0.x / 1000, $0.y / 1000] : nil }
    return AppWords.read(MapRows.self, "map", input) ?? MapRows()
  }
}
