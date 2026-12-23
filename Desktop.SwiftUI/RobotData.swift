// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Geometry and sensors of one robot, as `docs/ui-spec/data/robot-s50.json`
/// gives them (metres, x forward, y to the left, origin at the wheel axle).
struct RobotDescription: Decodable {
  struct Body: Decodable { let radiusM: Double }
  struct Wheel: Decodable {
    let id, label: String
    let x, y: Double
    let encoderTicksPerRev: Int
    let encoderRateHz: Double
  }
  struct Cliff: Decodable {
    let id, label, short: String
    let x, y, triggerMm: Double
    let mounted: String
  }
  struct WallFollow: Decodable {
    let id, label: String
    let x, y, yawDeg: Double
    let mounted: String
  }
  struct Lidar: Decodable {
    let id, label: String
    let x, y, turretRadiusM: Double
    /// Height of the scanner's optical plane above the floor, from the robot model.
    let zM: Double?
    let uartDomain: String
  }
  struct IMU: Decodable {
    let id, label: String
    let x, y: Double
    let bus, drdyChannel: String
  }
  struct Bumper: Decodable {
    let id, label: String
    let coverageDeg: Double
    let switches: [String]
    let triggerMm: Double
  }
  struct Point: Decodable { let x, y: Double }
  struct PhysicalButton: Decodable {
    let id, label, key, domain: String
  }
  struct Callouts: Decodable { let left, right: [String] }

  let body: Body
  let wheels: [Wheel]
  let cliffSensors: [Cliff]
  let wallFollow: WallFollow
  let lidar: Lidar
  let imu: IMU
  let bumper: Bumper
  let dockIrReceivers: [Point]
  let dockIrTopBeacon: Bool
  let physicalButtons: [PhysicalButton]
  let twinCallouts: Callouts

  static let dockIRLabel = "Dock IR ×3"
}

/// One label of the robot twin with the point it guides to.
struct TwinCallout: Identifiable {
  // Bind sensor channels by model ID. Display labels and the side of the
  // drawing can change independently of the ADC ranks and wheel order.
  enum Kind { case cliff(String), dock, bumper, imu, wheel(String), wall, lidar }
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

extension RobotDescription {
  /// The callouts in the order the description lists them, left column then right.
  func callouts() -> [TwinCallout] {
    func make(_ name: String, _ side: TwinCallout.Side) -> TwinCallout? {
      if let c = cliffSensors.first(where: { $0.label == name }) {
        return TwinCallout(
          name: name, kind: .cliff(c.id), side: side, target: CGPoint(x: c.x, y: c.y), underneath: true,
          detail: "\(c.id) · \(c.mounted) · trigger \(Int(c.triggerMm)) mm")
      }
      if name == Self.dockIRLabel {
        // The label stands for three receivers: the guide goes to the one on its own side.
        let r = dockIrReceivers.first { side == .left ? $0.y > 0.01 : $0.y < -0.01 }
          ?? dockIrReceivers.first ?? Point(x: 0.17, y: 0)
        return TwinCallout(
          name: name, kind: .dock, side: side, target: CGPoint(x: r.x, y: r.y), underneath: false,
          detail: "dock IR receivers ×\(dockIrReceivers.count)")
      }
      if name == bumper.label {
        let a = (side == .left ? 1.0 : -1.0) * 50 * Double.pi / 180
        return TwinCallout(
          name: name, kind: .bumper, side: side,
          target: CGPoint(x: body.radiusM * cos(a), y: body.radiusM * sin(a)), underneath: false,
          detail: "\(bumper.id) · \(Int(bumper.coverageDeg))° · trigger \(bumper.triggerMm) mm")
      }
      if name == imu.label {
        return TwinCallout(
          name: name, kind: .imu, side: side, target: CGPoint(x: imu.x, y: imu.y), underneath: false,
          detail: "\(imu.id) · \(imu.bus)")
      }
      if let w = wheels.first(where: { $0.label == name }) {
        return TwinCallout(
          name: name, kind: .wheel(w.id), side: side, target: CGPoint(x: w.x, y: w.y), underneath: false,
          detail: "\(w.id) · \(w.encoderTicksPerRev) pulses/rev")
      }
      if name == wallFollow.label {
        return TwinCallout(
          name: name, kind: .wall, side: side, target: CGPoint(x: wallFollow.x, y: wallFollow.y),
          underneath: true, detail: wallFollow.id)
      }
      if name == lidar.label {
        return TwinCallout(
          name: name, kind: .lidar, side: side, target: CGPoint(x: lidar.x, y: lidar.y),
          underneath: false, detail: lidar.id)
      }
      return nil
    }
    return twinCallouts.left.compactMap { make($0, .left) }
      + twinCallouts.right.compactMap { make($0, .right) }
  }
}

/// The analyzer's channel list, `docs/ui-spec/data/analyzer-channels.json`.
struct AnalyzerChannelList: Decodable {
  struct Domain: Decodable {
    let id, label, soc, toggleLabel: String
  }
  struct Channel: Decodable, Identifiable {
    let id, domain, name, kind: String
    let sampleValue, note: String?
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
        return String(localized: "The data file \(name).json is missing from the app bundle.")
      }
    }
  }

  /// The bundle's Resources first; a bare binary run from the checkout reads
  /// the same files through the build's recorded workspace root.
  static func url(_ name: String) -> URL? {
    if let url = Bundle.main.url(forResource: name, withExtension: "json") { return url }
    guard let root = Bundle.main.object(forInfoDictionaryKey: "WorkspaceRoot") as? String else {
      return nil
    }
    let url = URL(fileURLWithPath: root).appendingPathComponent("docs/ui-spec/data/\(name).json")
    return FileManager.default.fileExists(atPath: url.path) ? url : nil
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
