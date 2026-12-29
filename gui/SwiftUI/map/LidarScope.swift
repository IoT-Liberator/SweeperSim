// SPDX-License-Identifier: Apache-2.0
import CoreGraphics

/// The scanner's current rays around the robot, which faces up.
enum LidarScope {
  struct Ray: Equatable {
    /// From the centre of the scope.
    var end: CGPoint
    /// Whether the echo is within the range.
    var echo: Bool
  }

  /// A ray counts for half a second of the run.
  private static let age: UInt64 = 36_000_000

  /// The rays at `now`, 72 MHz ticks, of a robot heading `yaw`, in a circle of
  /// `radius` points that stands for `range` metres. One beyond the range stops
  /// at the rim, without its echo.
  static func rays(_ beams: [Beam], now: UInt64, yaw: Double, range: Double, radius: Double) -> [Ray] {
    let s = sin(yaw), c = cos(yaw), scale = radius / range
    return beams.compactMap { beam in
      guard beam.distance > 0, beam.tick + age >= now else { return nil }
      let east = beam.x - beam.ox, north = beam.y - beam.oy
      let dx = scale * (s * east - c * north), dy = -scale * (c * east + s * north)
      let k = min(1, radius / max(hypot(dx, dy), 1e-9))
      return Ray(end: CGPoint(x: dx * k, y: dy * k), echo: k == 1)
    }
  }
}
