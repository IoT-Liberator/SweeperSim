// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The panel keys of the S50, which its description does not have
/// (`gui/shared/data/robot-s50.json`).
struct RobotPanel: Decodable {
  struct PhysicalButton: Decodable {
    /// `start`, `dock` or `spot`.
    let id, key, domain: String
  }
  let physicalButtons: [PhysicalButton]
}

/// One label of the robot twin with the point it guides to.
struct TwinCallout: Identifiable {
  /// The sensor channels are bound by the order of the description: floor
  /// sensors left front, right front, left side, right side; wheels left, right.
  enum Kind { case cliff(Int), dock, bumper, imu, wheel(Int), wall, proximity, lidar }
  enum Side { case left, right }
  let name: String
  let kind: Kind
  let side: Side
  /// Where the guide line ends, in metres (x forward, y left).
  let target: CGPoint
  let underneath: Bool
  /// The identifier and threshold from the description, for the tooltip.
  let detail: String
  var id: String { name }
}

extension RobotGeometry {
  /// One callout per part the robot has: left column, then right, each from the
  /// front to the back.
  func callouts() -> [TwinCallout] {
    var all = [TwinCallout]()
    // A part on the centre line goes left, the scanner right.
    func add(_ name: String, _ kind: TwinCallout.Kind, _ x: Double, _ y: Double,
             underneath: Bool = false, _ detail: String) {
      var side = y < 0 ? TwinCallout.Side.right : .left
      if y == 0, case .lidar = kind { side = .right }
      all.append(TwinCallout(
        name: name, kind: kind, side: side, target: CGPoint(x: x, y: y), underneath: underneath,
        detail: detail))
    }
    var floors = 0
    for sensor in rangers {
      // "cliff_front_left" reads "Cliff front-left".
      let words = sensor.name.split(separator: "_").map(String.init)
      var name = ([words.first?.capitalized ?? sensor.name] + [words.dropFirst().joined(separator: "-")])
        .filter { !$0.isEmpty }.joined(separator: " ")
      let detail = sensor.trigger.map { L.sensorDetailTrigger(id: sensor.name, distance: String(format: "%g", $0 * 1000)) } ?? sensor.name
      let kind: TwinCallout.Kind
      switch sensor.kind {
      case .floor:
        kind = .cliff(floors)
        floors += 1
      case .wall:
        kind = .wall
        name = L.sensorWallFollow
      case .proximity: kind = .proximity
      }
      add(name, kind, sensor.position[0], sensor.position[1], underneath: true, detail)
    }
    // One label stands for all the receivers: its guide goes to the leftmost.
    if let receiver = dockReceivers.max(by: { $0[1] < $1[1] }) {
      add(L.sensorDockIr(n: dockReceivers.count), .dock, receiver[0], receiver[1],
          L.sensorDetailReceivers(n: dockReceivers.count))
    }
    let angle = 50 * Double.pi / 180
    add(L.sensorBumper, .bumper, radius * cos(angle), radius * sin(angle),
        L.sensorDetailBumper(deg: String(format: "%.0f", bumperCoverage * 180 / .pi), distance: String(format: "%g", bumperTrigger * 1000)))
    if let imu { add(L.sensorImu, .imu, imu[0], imu[1], "imu") }
    for (i, wheel) in wheels.enumerated() {
      add(i == 0 ? L.sensorLeftWheel : L.sensorRightWheel, .wheel(i), wheel.position[0], wheel.position[1],
          L.sensorDetailPulsesPerTurn(n: Int(wheel.ticksPerRev.rounded())))
    }
    if let lidar { add(L.sensorLidar, .lidar, lidar.position[0], lidar.position[1], "lds") }
    let front = all.sorted { $0.target.x > $1.target.x }
    return front.filter { $0.side == .left } + front.filter { $0.side == .right }
  }
}

/// The analyzer's channel list, `gui/shared/data/analyzer-channels.json`.
struct AnalyzerChannelList: Decodable {
  struct Domain: Decodable {
    let id: String
  }
  struct Channel: Decodable, Identifiable {
    let id, domain, kind: String
  }
  struct Layout: Decodable {
    let rowHeightPx, nameColumnPx, defaultWindowMs: Double
  }
  let domains: [Domain]
  let channels: [Channel]
  let layout: Layout
}

enum SpecData {
  enum Failure: LocalizedError {
    case missing(String)
    var errorDescription: String? {
      switch self {
      case .missing(let name):
        return L.errorData(name: "\(name).json")
      }
    }
  }

  static func url(_ name: String) -> URL? {
    Bundle.main.url(forResource: name, withExtension: "json")
  }

  static func load<T: Decodable>(_ name: String, as type: T.Type = T.self) -> Result<T, Error> {
    guard let url = url(name) else { return .failure(Failure.missing(name)) }
    do {
      let decoder = JSONDecoder()
      decoder.keyDecodingStrategy = .convertFromSnakeCase
      return .success(try decoder.decode(T.self, from: Data(contentsOf: url)))
    } catch {
      return .failure(error)
    }
  }
}
