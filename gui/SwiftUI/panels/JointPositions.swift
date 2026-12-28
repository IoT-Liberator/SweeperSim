// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The right column's section beside 3D Model and Physics: where each joint
/// stands, the text equivalent of the 3D view. Updated with the UI's regular drain.
struct JointPositions: View {
  @ObservedObject var history: PhysicsHistory

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: L.modelJoints) { EmptyView() }
      if let s = history.latest {
        KeyValueRow(key: L.modelLeftWheel, value: degrees(s.angleL))
        KeyValueRow(key: L.modelRightWheel, value: degrees(s.angleR))
        KeyValueRow(key: L.modelLeftSuspension, value: mm(s.suspensionL))
        KeyValueRow(key: L.modelRightSuspension, value: mm(s.suspensionR))
        KeyValueRow(key: L.modelCastorSwivel, value: degrees(s.swivel))
        KeyValueRow(key: L.modelCastorRoller, value: s.hasRoller ? degrees(s.roller) : nil)
        KeyValueRow(key: L.sensorBumper, value: mm(s.bumper))
        // The cap sits on the scanner's head: a robot without one has neither.
        if s.hasHead || s.hasCap {
          KeyValueRow(key: L.modelScannerCap, value: s.hasCap ? mm(s.cap) : nil)
          KeyValueRow(key: L.sensorLidar, value: s.hasHead ? degrees(s.head) : nil)
        }
      } else {
        NoSignal()
      }
    }
  }

  private func degrees(_ radians: Double) -> String { Units.degrees(radians) + "°" }

  private func mm(_ metres: Double) -> String { Units.fixed(metres * 1_000, 2, signed: true) + " mm" }
}
