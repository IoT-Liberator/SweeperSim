// SPDX-License-Identifier: Apache-2.0
import Combine
import Foundation

/// C layout of sweepersim_native_robot_live_v1. One robot-run sample, independent
/// of the bench, the pin trace and the rate at which stdout is collected.
struct RobotLiveV1: Sendable, Equatable {
  static let size: UInt32 = 184
  var abi: UInt32 = 0, size = RobotLiveV1.size, run: UInt32 = 0, epoch: UInt32 = 0
  var sequence: UInt64 = 0, ticks: UInt64 = 0  // 72 MHz board clock
  var forward = 0.0, yawRate = 0.0  // body m/s, rad/s
  var rimL = 0.0, rimR = 0.0, dutyL = 0.0, dutyR = 0.0  // m/s, signed fractions
  var pulsesL: UInt64 = 0, pulsesR: UInt64 = 0
  var travelMM = 0.0, x = 0.0, y = 0.0, yaw = 0.0, rpm = 0.0  // shell, scene m and rad, scanner
  var flags: UInt32 = 0, bumper: UInt32 = 0, cliff: UInt32 = 0, wall: UInt32 = 0
  var cliffFL: UInt16 = 0, cliffFR: UInt16 = 0, cliffSL: UInt16 = 0, cliffSR: UInt16 = 0
  var rawGX: Int16 = 0, rawGY: Int16 = 0, rawGZ: Int16 = 0
  var rawAX: Int16 = 0, rawAY: Int16 = 0, rawAZ: Int16 = 0
  var imuHz: UInt32 = 0
  var rays: UInt64 = 0  // bearings measured in this sweep, cleared on stop
}

/// C layout of SweeperSimViewSignalsV1. The runtime projects a complete live
/// sample into this snapshot without reading or mutating the simulator.
struct SignalInfo: Sendable {
  var abi: UInt32 = 0, size = UInt32(MemoryLayout<Self>.stride)
  var sil: UInt32 = 0, lidar: UInt32 = 0
  var rays: UInt64 = 0
  var imu: UInt32 = 0, imuHz: UInt32 = 0
  var gyroX = 0.0, gyroY = 0.0, gyroZ = 0.0
  var accelX = 0.0, accelY = 0.0, accelZ = 0.0
  var wall: UInt32 = 0, wallSelected: UInt32 = 0
  var cliffADC: UInt32 = 0
  private var cliffFL: UInt32 = 0, cliffFR: UInt32 = 0, cliffSL: UInt32 = 0, cliffSR: UInt32 = 0
  var bumperL: UInt32 = 0, bumperR: UInt32 = 0, wheelL: UInt32 = 0, wheelR: UInt32 = 0
  var ir: UInt32 = 0
  private var maskL: UInt32 = 0, maskT: UInt32 = 0, maskR: UInt32 = 0
  private struct Receiver: Sendable {
    var innerL: UInt32 = 0, innerR: UInt32 = 0, outerL: UInt32 = 0, outerR: UInt32 = 0
    var sectors: [UInt32] { [innerL, innerR, outerL, outerR] }
  }
  private var left = Receiver(), top = Receiver(), right = Receiver()
  var seated: UInt32 = 0, pilot: UInt32 = 0, rated: UInt32 = 0, charging: UInt32 = 0
  private var padding: UInt32 = 0

  var cliff: [UInt32] { [cliffFL, cliffFR, cliffSL, cliffSR] }
  var masks: [UInt32] { [maskL, maskT, maskR] }
  var sectors: [[UInt32]] { [left.sectors, top.sectors, right.sectors] }
}

extension TraceLibrary {
  func signals(_ row: RobotLiveV1) -> SignalInfo? {
    var info = SignalInfo()
    let status = withUnsafePointer(to: row) { signalsCall($0, &info) }
    guard status == 0, info.abi == 1, info.size == MemoryLayout<SignalInfo>.stride else { return nil }
    return info
  }
}

final class RobotLiveReader {
  typealias Call = @convention(c) (UnsafeMutableRawPointer?) -> Int32
  private let keepAlive: AnyObject
  private let call: Call
  private let previousRun: UInt32

  /// Created before the worker starts. The library may still hold the
  /// last sample of the preceding run while the new board boots.
  init(keepAlive: AnyObject, call: @escaping Call) {
    self.keepAlive = keepAlive
    self.call = call
    var previous = RobotLiveV1()
    previousRun = call(&previous) == 0 ? previous.run : 0
  }

  func read() -> RobotLiveV1? {
    var row = RobotLiveV1()
    guard call(&row) == 0, row.abi == 1, row.size == RobotLiveV1.size,
      row.run != 0, row.run != previousRun, row.sequence > 0 else { return nil }
    return row
  }
}

/// Only the inspector subscribes, and its numbers change ten times a second at
/// most. Sampling does not wake the whole window
/// or change the cadence at which LinuxRun drains output and sends control.
@MainActor final class RobotLive: ObservableObject {
  @Published private(set) var latest: RobotLiveV1?
  private var timer: AnyCancellable?
  private var reader: RobotLiveReader?

  func attach(_ reader: RobotLiveReader?) {
    timer = nil
    self.reader = reader
    latest = nil
    guard reader != nil else { return }
    timer = Timer.publish(every: 1.0 / 10, on: .main, in: .common)
      .autoconnect().sink { [weak self] _ in self?.sample() }
  }

  func sample() {
    let next = reader?.read()
    if next != latest { latest = next }
  }
}
