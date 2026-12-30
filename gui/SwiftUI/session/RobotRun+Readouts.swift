// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the run's state reads as where a view asks for more than one property.
extension RobotRun {
  /// What the two consoles are called.
  var linuxConsoleTitle: String {
    hasLinux || isBench || hasBoard ? L.panelLinuxConsole : L.panelFirmwareConsole
  }
  var mcuConsoleTitle: String { hasBoard ? L.panelMcuConsole : L.termMcu }

  /// What the views of the motion processor show of it, with the robot's latest
  /// live `sample`.
  func mcuOutputs(_ sample: RobotLiveV1?) -> McuOutputs {
    McuOutputs(bench: isBench ? bench : nil, sample: sample)
  }

  /// The counters of an emulated board, with what its drawings say beside them.
  var counted: [String: String] {
    var told = [String: String]()
    if hasBoard { told = counters.mapValues { String($0) } }
    if let gap = syncGapMs {
      let state = syncLagging == true ? L.statusSyncLagging : L.statusSyncInSync
      told["clock_gap"] = String(format: "%.3f ms · ", gap) + state
    }
    if let pct = liveLedPwmPct { told["led_pwm"] = String(format: "%.1f %%", pct) }
    return told
  }

  /// The row the details window reads: the run's newest, else the one it ended with.
  /// An MCU alone is told where it stands by its own row.
  var newestRow: RobotLiveV1? {
    var row = snapshots?.live ?? lastRow
    guard isBench, let bench else { return row }
    if row == nil {
      var alone = RobotLiveV1()
      alone.sequence = bench.ticks + 1
      (alone.forward, alone.rimL, alone.rimR) = ((bench.wheels[0] + bench.wheels[1]) / 2, bench.wheels[0], bench.wheels[1])
      (alone.dutyL, alone.dutyR) = (bench.duty[0], bench.duty[1])
      (alone.pulsesL, alone.pulsesR) = (bench.pulses[0], bench.pulses[1])
      alone.rpm = bench.scannerRPM ?? 0
      row = alone
    }
    (row!.x, row!.y, row!.yaw) = bench.pose
    return row
  }
  var newestTruth: BrushTruth { snapshots?.truth ?? lastTruth ?? BrushTruth() }
}
