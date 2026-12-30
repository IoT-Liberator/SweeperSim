// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One tick is the emulator's 72 MHz accounting unit, not an instruction
/// timestamp measured on a physical S50.
let ticksPerMS: UInt64 = 72_000

/// The MCU alone as it last stood: its row and, while a view shows them, its
/// registers.
struct BenchState: Sendable {
  var row: sweepersim_mcu_v1
  var registers: [String: UInt64] = [:]

  var ticks: UInt64 { row.tick }
  var moves: Bool { row.flags & SWEEPERSIM_MCU_MOVES != 0 }
  var halted: Bool { row.flags & SWEEPERSIM_MCU_HALTED != 0 }
  var ready: Bool { row.flags & SWEEPERSIM_MCU_READY != 0 }
  var version: Bool { row.flags & SWEEPERSIM_MCU_VERSION != 0 }
  var replies: UInt64 { row.replies }
  var dataBytes: UInt64 { row.imu_bytes }
  var edges: UInt64 { row.imu_edges }
  var hclk: UInt32 { row.hclk_hz }
  /// Why it halted, or why the last command was refused.
  var why: String? {
    let text = rowText(row.why)
    return text.isEmpty ? nil : text
  }
  var ledPwmPct: Double? { row.lamp_pct >= 0 ? row.lamp_pct : nil }
  var scannerRPM: Double? { row.scanner_rpm >= 0 ? row.scanner_rpm : nil }

  func register(_ name: String) -> UInt32? { registers[name].map { UInt32(truncatingIfNeeded: $0) } }

  var pose: (x: Double, y: Double, yaw: Double) { (row.pose.0, row.pose.1, row.pose.2) }
  var command: [Double] { [row.command.0, row.command.1] }
  var duty: [Double] { [row.duty.0, row.duty.1] }
  var wheels: [Double] { [row.rim.0, row.rim.1] }
  var pulses: [UInt64] { [row.pulses.0, row.pulses.1] }
  var accel: [Double] { [row.accel.0, row.accel.1, row.accel.2] }
  var gyro: [Double] { [row.gyro.0, row.gyro.1, row.gyro.2] }
  /// A bit a closed switch, and a bit a floor sensor without floor.
  var bumper: UInt32 { row.bumper }
  var cliff: UInt32 { row.cliff }
  /// The bumper and floor reports it last sent Linux.
  var reportedBumper: [Int16] { [row.reported.0, row.reported.1] }
  var reportedCliff: [Int16] { [row.reported.2, row.reported.3] }
}

/// What the views of the motion processor show of it: the bench's own state or,
/// in a robot run, what the live sample carries.
struct McuOutputs: Equatable {
  var ticks: UInt64?
  /// Left and right motor PWM, signed fractions.
  var duty: [Double]?
  /// Closed bumper switches, bit 0 left and bit 1 right.
  var bumper: UInt32?

  init() {}
  init(bench: BenchState?, sample: sweepersim_live_v1?) {
    if let bench {
      ticks = bench.ticks
      if bench.moves { (duty, bumper) = (bench.duty, bench.bumper) }
    } else if let sample {
      (ticks, duty, bumper) = (mcuTicks(ns: sample.ns), [sample.duty.0, sample.duty.1], sample.bumper)
    }
  }
}

/// What "run until" waits for on the bench.
enum BenchGoal: Sendable { case reply, imu }
