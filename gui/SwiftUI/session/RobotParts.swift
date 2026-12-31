// SPDX-License-Identifier: Apache-2.0
import Foundation

/// A panel key of a robot: `start`, `dock` or `spot`, pressed by A, B or C.
struct PanelKey: Equatable {
  let id, key: String
  static let all = [PanelKey(id: "start", key: "A"), PanelKey(id: "dock", key: "B"), PanelKey(id: "spot", key: "C")]

  /// What the key is for.
  var title: String {
    switch id {
    case "start": L.keysStart
    case "dock": L.keysDock
    default: L.keysSpot
    }
  }

  var command: AppCommand {
    switch id {
    case "start": AppCommand.keyA
    case "dock": AppCommand.keyB
    default: AppCommand.keyC
    }
  }
}

/// A part a hand can take off a robot: `bin`, `cloth` or `tank`.
struct RemovablePart: Decodable, Equatable, Identifiable {
  let id: String
  /// It is on when a run starts.
  let fitted: Bool
  /// A firmware library is told of it, not only an emulated processor.
  let libraries: Bool

  var title: String {
    switch id {
    case "bin": L.removableBin
    case "cloth": L.removableCloth
    case "tank": L.removableTank
    default: id
    }
  }
}

/// One label of the robot twin with the point it guides to.
struct TwinCallout: Decodable, Identifiable {
  let name: String
  /// `cliff0` to `cliff3`, `dock`, `wall`, `bumper`, `imu`, `wheel0`, `wheel1`,
  /// `proximity` or `lidar`.
  let part: String
  let left: Bool
  /// x forward, y left, metres.
  let at: [Double]
  /// The identifier and threshold from the description, for the tooltip.
  let detail: String
  var id: String { name }
  var target: CGPoint { CGPoint(x: at[0], y: at[1]) }
}

/// A command of the robot's phone app that a run takes.
struct PhoneCommand: Decodable, Sendable, Identifiable {
  let id, title: String
}
