// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The names of the ports, buses and timers of a robot's board, as the
/// engine's catalog gives them. A view writes a name only where the board has
/// one, and says the part otherwise, as `gui/shared/src/board.rs` does for the
/// other apps.
struct BoardNames: Decodable, Equatable {
  private let names: [String: String]

  init(_ names: [String: String] = [:]) { self.names = names }

  init(from decoder: Decoder) throws {
    names = try decoder.singleValueContainer().decode([String: String].self)
  }

  subscript(key: String) -> String? { names[key] }

  /// `template` with a name for each `{word}`; nil where one is not told.
  func fill(_ template: String) -> String? {
    var parts = template.split(separator: "{", omittingEmptySubsequences: false)
    var out = String(parts.removeFirst())
    for part in parts {
      guard let close = part.firstIndex(of: "}"), let name = names[String(part[..<close])] else { return nil }
      out += name + part[part.index(after: close)...]
    }
    return out
  }

  /// The wheel encoder of one side, by its pin where that is told.
  func encoder(left: Bool) -> String {
    guard let pin = names[left ? "left_encoder" : "right_encoder"] else {
      return left ? L.analyzerChannelLeftEncoder : L.analyzerChannelRightEncoder
    }
    return left ? L.analyzerChannelEncoderLeft(pin: pin) : L.analyzerChannelEncoderRight(pin: pin)
  }

  /// The title of the IMU's box and rows.
  var imuTitle: String { names["imu_maker"].map { L.mcuNodeImuOf(maker: $0) } ?? L.sensorImu }
}
