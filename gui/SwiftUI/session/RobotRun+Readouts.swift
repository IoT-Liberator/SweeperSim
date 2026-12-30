// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the run's state reads as where a view asks for more than one property.
extension RobotRun {
  /// What the two consoles are called.
  var linuxConsoleTitle: String {
    hasLinux || isBench || hasBoard ? L.panelLinuxConsole : L.panelFirmwareConsole
  }
  var mcuConsoleTitle: String { hasBoard ? L.panelMcuConsole : L.termMcu }

  /// The row the details window reads: the run's newest, else the one it ended
  /// with.
  var newestRow: sweepersim_live_v1? {
    shownRun == 0 ? nil : handle?.rows(SWEEPERSIM_APP_LIVE, as: sweepersim_live_v1.self).first
  }
  var newestTruth: BrushTruth {
    let row = shownRun == 0 ? nil : handle?.rows(SWEEPERSIM_APP_TRUTH, as: sweepersim_truth_v1.self).first
    return row.map { BrushTruth($0, run: UInt32(truncatingIfNeeded: shownRun)) } ?? BrushTruth()
  }
  /// The electrical channels, where the run records them and the power page is
  /// on screen.
  var electrical: SweeperSimViewElectricalV1? {
    shownRun == 0 ? nil : handle?.rows(SWEEPERSIM_APP_ELECTRICAL, as: SweeperSimViewElectricalV1.self).first
  }
}
