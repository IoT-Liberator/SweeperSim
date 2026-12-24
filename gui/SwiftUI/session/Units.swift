// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The decimals a measured value is shown with, one function for each unit the
/// app shows it in. `gui/shared/src/units.rs` has the same ones.
enum Units {
  static func metres(_ m: Double) -> String { String(format: "%.2f", m) }
  static func degrees(_ radians: Double) -> String { String(format: "%.1f", radians * 180 / .pi) }
  static func millimetresPerSecond(_ metresPerSecond: Double, signed: Bool = false) -> String {
    String(format: signed ? "%+.0f" : "%.0f", metresPerSecond * 1000)
  }
  static func radiansPerSecond(_ rate: Double) -> String { String(format: "%.2f", rate) }
  /// A PWM duty from 0 to 1.
  static func percent(_ duty: Double) -> String { String(format: "%.1f", duty * 100) }
  static func rpm(_ turns: Double) -> String { String(format: "%.0f", turns) }
  static func millimetres(_ mm: Double) -> String { String(format: "%.2f", mm) }
}
