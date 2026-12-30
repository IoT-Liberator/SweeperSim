// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One value for the drawing, its help and VoiceOver. Compact values can use
/// two lines within the existing row. The name stays the accessibility label.
struct TwinReading: Decodable, Equatable {
  enum State: String, Decodable {
    case normal, alert
    case noSignal = "no_signal"
    case notModelled = "not_modelled"
  }
  let state: State
  let text: String
  let detail: String
  let rate: String?

  init(_ text: String, _ state: State = .normal, detail: String? = nil, rate: String? = nil) {
    self.state = state
    self.text = text
    self.detail = detail ?? text
    self.rate = rate
  }

  static let none = TwinReading(L.sensorValueNoSignal, .noSignal)
}

struct TelemetryTile: Decodable, Identifiable {
  let title: String
  let value: String?
  let note: String
  let help: String?
  let unavailable: String
  var id: String { title }
  var accessible: String { "\(value ?? unavailable), \(note)" }
}

/// What the robot column says, as the app's library words it.
struct ColumnRows: Decodable {
  var parts = [String: TwinReading]()
  var tiles = [TelemetryTile]()
}

/// The robot column and the drawing beside it. A run's history can outlive it,
/// so a sample is only accepted while the run is active.
struct RobotReadings {
  private let rows: ColumnRows
  /// Closed bumper switches, bit 0 left and bit 1 right.
  let bumperContact: UInt32?

  fileprivate init(rows: ColumnRows, bumperContact: UInt32?) {
    self.rows = rows
    self.bumperContact = bumperContact
  }

  var tiles: [TelemetryTile] { rows.tiles }

  func reading(_ callout: TwinCallout) -> TwinReading { rows.parts[callout.part] ?? .none }
}

private struct ColumnAsk: Encodable {
  let run: UInt64
  let lidar, data_ready: Bool
  let imu_bus: String?
}

extension RobotRun {
  /// What the robot column says of the run. `sample` is its latest live row,
  /// which the bumper is drawn from.
  func readings(sample: sweepersim_live_v1?) -> RobotReadings {
    // What the library takes from the run is followed here.
    _ = traceGaps
    let live = running ? sample.flatMap { $0.sequence == 0 ? nil : $0 } : nil
    let alone = running && isBench ? bench : nil
    let ask = ColumnAsk(run: shownRun, lidar: hasLidar, data_ready: dataReadyNamed, imu_bus: board["imu"])
    return RobotReadings(
      rows: AppWords.read(ColumnRows.self, "column", ask, of: handle) ?? ColumnRows(),
      bumperContact: live?.bumper ?? alone.flatMap { $0.moves ? $0.bumper : nil })
  }
}
