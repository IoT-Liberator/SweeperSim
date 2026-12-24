// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One tick is the emulator's 72 MHz accounting unit, not an instruction
/// timestamp measured on a physical S50.
let ticksPerMS: UInt64 = 72_000

struct MotionReport: Decodable, Sendable {
  let tick, ms: UInt64
  let wheels: [Int32]
  // Acceleration [0..2], gyro [3..5], quaternion XYZW [6..9], filtered count [10].
  let values: [Double?]
}
struct MotionState: Decodable, Sendable {
  let command, duty, wheels, pose, imuA, imuG: [Double]
  let pulses: [UInt64]
  let received: UInt64
  let reports: [MotionReport]
}

struct SensorState: Decodable, Sendable {
  struct Event: Decodable, Sendable {
    let tick: UInt64
    let text: String
  }
  let bumper, cliff: Int
  let mm: [Double]
  let points: [[Double]]
  let tlv: [[UInt8]?]
  let changes: [Event]
}
struct Snapshot: Decodable, Sendable {
  let sensors: SensorState?
  let lidar: ScanState?
  let contact: Bool?
  let motion: MotionState?
  let ticks: UInt64
  let regs: [UInt32]
  let peripherals: [UInt32?]
  let vtor: UInt32
  let hclk: UInt32
  let ready: Bool
  let version: Bool
  let replies: UInt64
  let dataBytes: UInt64
  let edges: UInt64
  let ledPwmPct: Double?
  let events: [[UInt64]]
  let error: String?
}

/// What "run until" waits for on the bench.
enum BenchGoal: Sendable { case reply, imu }

