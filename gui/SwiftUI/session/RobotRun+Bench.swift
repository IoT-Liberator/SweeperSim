// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The MCU alone: run, step, drive and place it.
extension RobotRun {
  /// Run, or run until the next reply or IMU read. The bench pauses there.
  func runBench(until goal: BenchGoal? = nil) {
    // A paused bench with a step still in flight takes no run.
    guard isBenchRun, commandable, bench != nil, !(paused && benchBusy) else { return }
    if let goal {
      benchUntil = goal
      tell(["until": goal == .reply ? "mcu_reply" : "imu_read"])
    } else if paused {
      tell("play")
    }
  }

  func pauseBench() {
    guard isBenchRun, commandable, !paused else { return }
    benchUntil = nil
    tell("play")
  }

  func stepBench(_ ticks: UInt64) {
    guard isBenchRun, commandable, paused, !benchBusy, bench != nil else { return }
    benchBusy = true
    tell(["step": ticks])
  }

  /// The setpoints go to the MCU as the application processor would send
  /// them. A paused bench starts, since nothing moves otherwise.
  func driveBench(_ speed: Double, _ turn: Double) {
    guard isBenchRun, commandable, bench != nil else { return }
    // Driving ends a wait for a reply or a data byte.
    benchUntil = nil
    tell(["drive": [speed, turn]])
  }

  /// Whether the bench's robot stands in a scene, where it can be placed.
  var benchCanPlace: Bool { running && benchHouse }

  /// Put the robot at `pose` (metres and radians) in the scene, paused.
  func placeBench(at pose: [Double]) {
    guard benchCanPlace, isBenchRun, commandable else { return }
    benchUntil = nil
    tell(["place": pose])
  }
}
