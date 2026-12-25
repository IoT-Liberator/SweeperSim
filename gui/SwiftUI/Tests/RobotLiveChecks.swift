// SPDX-License-Identifier: Apache-2.0
import Foundation

extension SessionChecks {
  @MainActor static func checkRobotLive(api: TraceLibrary) {
    typealias Layout = MemoryLayout<RobotLiveV1>
    precondition(Layout.size == 184 && Layout.stride == 184 && RobotLiveV1().size == 184)
    let fields: [PartialKeyPath<RobotLiveV1>] = [
      \.abi, \.size, \.run, \.epoch, \.sequence, \.ticks, \.forward, \.yawRate,
      \.rimL, \.rimR, \.dutyL, \.dutyR, \.pulsesL, \.pulsesR, \.travelMM, \.x, \.y, \.yaw, \.rpm,
      \.flags, \.bumper, \.cliff, \.wall, \.cliffFL, \.cliffFR, \.cliffSL, \.cliffSR,
      \.rawGX, \.rawGY, \.rawGZ, \.rawAX, \.rawAY, \.rawAZ, \.imuHz, \.rays,
    ]
    let offsets = [0, 4, 8, 12, 16, 24, 32, 40, 48, 56, 64, 72, 80, 88, 96, 104, 112, 120, 128,
                   136, 140, 144, 148, 152, 154, 156, 158, 160, 162, 164, 166, 168, 170, 172, 176]
    precondition(fields.map { Layout.offset(of: $0)! } == offsets)

    let snapshots = Snapshots()
    let live = RobotLive()
    live.attach(snapshots)
    live.sample()
    precondition(live.latest == nil)

    var row8 = RobotLiveV1(
      abi: 1, run: 8, sequence: 1, ticks: 180_000, forward: -0.125, yawRate: 1,
      rimL: -0.25, rimR: 0.125, dutyL: -0.5, dutyR: 0.25, pulsesL: 1 << 35, pulsesR: 42,
      travelMM: 1.5, x: -0.1, y: 1.25, yaw: -0.5, rpm: 300, flags: 0xD5F,
      bumper: 1, cliff: 4, wall: 2837, cliffFL: 50, cliffFR: 60, cliffSL: 3000, cliffSR: 70,
      rawGX: -1024, rawGY: 0, rawGZ: 1024, rawAX: -8192, rawAY: 0, rawAZ: 16384, imuHz: 200, rays: 214)
    snapshots.tell(live: row8)
    live.sample()
    let row = live.latest!
    precondition(row == row8 && row.pulsesL > UInt32.max)
    precondition(MemoryLayout<SignalInfo>.stride == 208)
    let info = api.signals(row)!
    precondition(info.lidar == 2 && info.wall == 2 && info.wallSelected == 0)
    precondition(info.cliffADC == 1 && info.sil == 0 && info.cliff == [2, 0, 3, 2])
    precondition(info.imu == 1 && info.imuHz == 200 && info.rays == 214)
    precondition(abs(info.gyroZ - 1.09149277184) < 1e-10 && info.gyroX == -info.gyroZ && info.gyroY == 0)
    precondition(info.accelZ == 9.80665 && info.accelX == -info.accelZ / 2 && info.accelY == 0)
    row8.flags = 0xFA0
    snapshots.tell(live: row8)
    live.sample()
    let sil = api.signals(live.latest!)!
    precondition(sil.sil == 1 && sil.wallSelected == 1)
    precondition(sil.imu == 0 && sil.cliffADC == 0)
    live.attach(nil)
    live.sample()
    precondition(live.latest == nil)
    print("ROBOT_LIVE_OK layout 184, signed IMU, masks, silence and detach")
  }
}
