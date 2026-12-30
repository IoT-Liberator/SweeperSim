// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One line of the joints: a value, or a left and a right one.
struct Joint: Equatable {
  let label: String
  let value: String
  var right: String? = nil
}

/// The joints of one physics step, in the units of the plots, as
/// `gui/shared/src/column.rs` has them for the other apps.
struct Joints {
  let single: [Joint]
  let paired: [Joint]

  /// A robot without a scanner has no lines for one.
  init(_ s: PhysicsV1, lidar: Bool) {
    func angle(_ radians: Double) -> String { Units.degrees(radians) }
    func tilt(_ radians: Double) -> String { Units.fixed(radians * 180 / .pi, 2) }
    // Inward is positive, as on the plots.
    func travel(_ metres: Double) -> String { Units.fixed(-metres * 1000, 2) }
    func one(_ label: String, _ unit: String, _ value: String?) -> Joint {
      Joint(label: "\(label) \(unit)", value: value ?? L.sensorValueNotModelled)
    }
    func pair(_ label: String, _ unit: String, _ l: Double, _ r: Double, _ text: (Double) -> String) -> Joint {
      Joint(label: "\(label) \(unit)", value: text(l), right: text(r))
    }
    var all = [
      one(L.inspectorLabelPitch, "°", tilt(s.pitch)),
      one(L.inspectorLabelRoll, "°", tilt(s.roll)),
      one(L.inspectorLabelYawRate, "rad/s", Units.radiansPerSecond(s.yawRate)),
      one(L.inspectorLabelBumper, "mm", travel(s.bumper)),
      one(L.inspectorLabelCastor, "°", angle(s.swivel)),
      one(L.inspectorLabelRoller, "°", s.hasRoller ? angle(s.roller) : nil),
    ]
    if lidar {
      // It stands on the bumper's side of the list.
      all.insert(one(L.inspectorLabelScannerCap, "mm", s.hasCap ? travel(s.cap) : nil), at: 4)
      all.append(one(L.inspectorLabelLidar, "rpm", s.hasHead ? Units.rpm(s.rpm) : nil))
      all.append(one(L.inspectorLabelBearing, "°", s.hasHead ? angle(s.head) : nil))
    }
    single = all
    paired = [
      pair(L.inspectorLabelAngle, "°", s.angleL, s.angleR, angle),
      pair(L.inspectorLabelSpeed, "rpm", s.speedL, s.speedR) { Units.fixed($0 * 30 / .pi, 1) },
      pair(L.inspectorLabelLoad, "N", s.loadL, s.loadR) { Units.fixed($0, 2) },
      pair(L.inspectorLabelSprings, "mm", s.suspensionL, s.suspensionR) { Units.fixed($0 * 1000, 2) },
    ]
  }
}
