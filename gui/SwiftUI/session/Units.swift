// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The decimals a measured value is shown with, one function for each unit the
/// app shows it in. `gui/shared/src/units.rs` has the same ones.
enum Units {
  static func metres(_ m: Double) -> String { fixed(m, 2) }
  /// An angle in degrees, within half a turn either way.
  static func wrappedDegrees(_ radians: Double) -> Double {
    let turned = radians * 180 / .pi
    return turned - 360 * ((turned - 180) / 360).rounded(.up)
  }
  static func degrees(_ radians: Double) -> String { fixed(wrappedDegrees(radians), 1) }
  static func millimetresPerSecond(_ metresPerSecond: Double, signed: Bool = false) -> String {
    fixed(metresPerSecond * 1000, 0, signed: signed)
  }
  static func radiansPerSecond(_ rate: Double) -> String { fixed(rate, 2) }
  /// A PWM duty from 0 to 1.
  static func percent(_ duty: Double) -> String { fixed(duty * 100, 1) }
  static func rpm(_ turns: Double) -> String { fixed(turns, 0) }
  static func millimetres(_ mm: Double) -> String { fixed(mm, 2) }
  /// The time of the 72 MHz `tick` in a run whose time began at the tick `zero`.
  static func analyzerMilliseconds(_ tick: UInt64, zero: Int64) -> String {
    fixed((Double(tick) - Double(zero)) / 72_000, 3)
  }

  /// `value` to so many places, and no minus before a zero.
  static func fixed(_ value: Double, _ places: Int, signed: Bool = false) -> String {
    unsignedZero(String(format: signed ? "%+.*f" : "%.*f", places, value), signed: signed)
  }
  static func unsignedZero(_ text: String, signed: Bool = false) -> String {
    guard text.hasPrefix("-"), text.dropFirst().allSatisfy({ $0 == "0" || $0 == "." }) else { return text }
    return (signed ? "+" : "") + text.dropFirst()
  }
}
