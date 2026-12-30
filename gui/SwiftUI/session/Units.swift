// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The decimals a measured value is shown with, one function for each unit the
/// app still formats itself; `gui/shared/src/units.rs` has the same rules.
enum Units {
  static func metres(_ m: Double) -> String { fixed(m, 2) }
  /// An angle in degrees, within half a turn either way.
  static func wrappedDegrees(_ radians: Double) -> Double {
    let turned = radians * 180 / .pi
    return turned - 360 * ((turned - 180) / 360).rounded(.up)
  }
  static func degrees(_ radians: Double) -> String { fixed(wrappedDegrees(radians), 1) }
  static func millimetresPerSecond(_ metresPerSecond: Double) -> String { fixed(metresPerSecond * 1000, 0) }
  static func radiansPerSecond(_ rate: Double) -> String { fixed(rate, 2) }
  /// A PWM duty from 0 to 1.
  static func percent(_ duty: Double) -> String { fixed(duty * 100, 1) }
  /// A speed of the list, as every app writes it (data/controls.json).
  static func speed(_ speed: Double) -> String {
    SharedData.speeds.firstIndex(of: speed).map { SharedData.speedLabels[$0] } ?? String(format: "%g×", speed)
  }
  static func rpm(_ turns: Double) -> String { fixed(turns, 0) }
  /// The time of the run's 72 MHz `tick`.
  static func analyzerMilliseconds(_ tick: UInt64) -> String { fixed(Double(tick) / 72_000, 3) }

  /// `value` to so many places, and no minus before a zero.
  static func fixed(_ value: Double, _ places: Int) -> String {
    let text = String(format: "%.*f", places, value)
    guard text.hasPrefix("-"), text.dropFirst().allSatisfy({ $0 == "0" || $0 == "." }) else { return text }
    return String(text.dropFirst())
  }
}
