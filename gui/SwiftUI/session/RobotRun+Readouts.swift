// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the run's state reads as where a view asks for more than one property.
extension RobotRun {
  /// What the two consoles are called.
  var linuxConsoleTitle: String {
    hasLinux || isBench || hasBoard ? L.panelLinuxConsole : L.panelFirmwareConsole
  }
  var mcuConsoleTitle: String { hasBoard ? L.panelMcuConsole : L.termMcu }

  /// The run's newest row, else the one it ended with.
  var newestRow: sweepersim_live_v1? {
    shownRun == 0 ? nil : handle?.rows(SWEEPERSIM_APP_LIVE, as: sweepersim_live_v1.self).first
  }
}
