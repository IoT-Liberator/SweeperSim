// SPDX-License-Identifier: Apache-2.0
import Foundation

// The rows of `session.h`, which the app is compiled against, and what the
// app's views make of them.

/// The MCU's clock as the views count it. Rows give nanoseconds.
func mcuTicks(ns: UInt64) -> UInt64 { (ns * ticksPerMS + 999_999) / 1_000_000 }

/// A `char` array of a row, up to its zero byte.
func rowText<T>(_ field: T) -> String {
  withUnsafeBytes(of: field) { String(decoding: $0.prefix { $0 != 0 }, as: UTF8.self) }
}

/// A fixed array of a row.
func rowArray<T, Element>(_ field: T, of _: Element.Type = Element.self) -> [Element] {
  withUnsafeBytes(of: field) { Array($0.bindMemory(to: Element.self)) }
}

extension BrushTruth {
  init(_ row: sweepersim_truth_v1, run: UInt32) {
    self.init(
      run: run, sequence: row.sequence, ticks: mcuTicks(ns: row.ns), x: row.pose.0, y: row.pose.1, yaw: row.pose.2,
      z: row.z, roll: row.roll, pitch: row.pitch, scannerX: row.scanner.0, scannerY: row.scanner.1,
      head: row.head, rpm: row.rpm, bin: row.bin, scannerZ: row.scanner_z, floorZ: row.floor_z,
      flags: row.flags, bins: row.bins)
  }
}

extension PhysicsV1 {
  init(_ row: sweepersim_physics_v1, run: UInt32, epoch: UInt32) {
    self.init(
      abi: 1, run: run, epoch: epoch, sequence: row.sequence, ticks: mcuTicks(ns: row.ns),
      roll: row.roll, pitch: row.pitch, accelX: row.accel.0, accelY: row.accel.1, accelZ: row.accel.2,
      yawRate: row.yaw_rate, suspensionL: row.suspension.0, suspensionR: row.suspension.1,
      compressionL: row.compression.0, compressionR: row.compression.1,
      angleL: row.angle.0, angleR: row.angle.1, speedL: row.speed.0, speedR: row.speed.1,
      rimL: row.rim.0, rimR: row.rim.1, loadL: row.load.0, loadR: row.load.1,
      swivel: row.swivel, roller: row.roller, bumper: row.bumper, cap: row.cap,
      head: row.head, rpm: row.rpm, flags: row.flags, model: row.model)
  }
}
