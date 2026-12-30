// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the run's state reads as where a view asks for more than one property.
extension RobotRun {
  /// What the two consoles are called.
  var linuxConsoleTitle: String {
    hasLinux || isBench || hasBoard ? L.panelLinuxConsole : L.panelFirmwareConsole
  }
  var mcuConsoleTitle: String { hasBoard ? L.panelMcuConsole : L.termMcu }

  /// The row the details window reads: the run's newest, else the one it ended with.
  var newestRow: sweepersim_live_v1? { snapshots?.live ?? lastRow }
  var newestTruth: BrushTruth { snapshots?.truth ?? lastTruth ?? BrushTruth() }
}
