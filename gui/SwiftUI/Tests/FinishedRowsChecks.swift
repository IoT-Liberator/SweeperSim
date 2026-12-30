// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The library's finished rows as the window gets them: the rows handed over,
/// the answers read. What they say is held by the tests of gui/shared.
func checkFinishedRows(runtime: URL) throws {
  let words = FinishedRows(runtime)!
  let robot = try RobotCatalog.read(library: runtime)[0]
  let callouts = robot.geometry.callouts ?? []
  precondition(callouts.count == 11 && callouts.filter(\.left).count > 4, "\(callouts.map(\.name))")
  let bumper = callouts.first { $0.part == "bumper" }!
  precondition(abs(bumper.target.x - bumper.target.y) < 1e-6 && bumper.detail.contains("180"), bumper.detail)

  var row = sweepersim_live_v1()
  row.sequence = 1
  row.flags = 0xF00 | 1 | 2 | 16
  row.pose = (1.25, -4.5, .pi / 2)
  row.rim = (0.125, -0.25)
  row.bumper = 2
  row.imu_hz = 100
  let readings = RobotReadings(
    words: words, running: true, sample: row, drdy: 3, imuBus: "SPI2", dataReady: true, lidar: true)
  let said = Dictionary(uniqueKeysWithValues: callouts.map { ($0.part, readings.reading($0)) })
  precondition(said["bumper"]?.state == .alert && said["imu"]?.rate == "100 Hz", "\(said)")
  precondition(said["wheel0"]!.text.hasPrefix("+125 mm/s"), said["wheel0"]!.text)
  precondition(readings.tiles.count == 6 && readings.tiles[0].value == "1.25 · -4.50 m", "\(readings.tiles)")
  precondition(readings.tiles[4].help!.hasSuffix(L.sensorValueEdges(n: 3)) && readings.bumperContact == 2)
  // A lost span of the transfers takes their count away.
  let lost = RobotReadings(
    words: words, running: true, sample: row, drdy: 3, recordWhole: false, imuBus: nil, dataReady: true, lidar: false)
  precondition(lost.tiles.count == 5 && !lost.tiles[4].help!.contains("DRDY edges"), "\(lost.tiles[4])")
  let stopped = RobotReadings(words: words, running: false, sample: row, imuBus: "SPI2", dataReady: true, lidar: true)
  precondition(callouts.allSatisfy { stopped.reading($0) == TwinReading.none } && stopped.tiles[0].value == nil)

  var step = PhysicsV1()
  step.ticks = 72_000_000
  step.flags = 1
  let joints = words.joints(step, lidar: true)
  precondition(joints.single.count == 9 && joints.paired.count == 4 && joints.paired[0].right != nil, "\(joints)")

  func page(_ page: DetailsPage) -> String { words.page(page, lidar: true) }
  let chassis = page(.chassis(count: 2, lost: 5, events: 0, sample: step))
  precondition(chassis.hasPrefix("T+1.0000 s\n\(L.physicsSamples(n: 2))   \(L.physicsSamplesLost(n: 5))"), chassis)
  precondition(page(.motors(row, bench: nil)).contains("1.25"), page(.motors(row, bench: nil)))
  precondition(page(.motors(nil, bench: nil)) == L.sensorValueNoSignal)
  var truth = BrushTruth()
  (truth.bin, truth.bins) = (7, 360)
  let imu = page(.imu(row, bench: nil, sample: step, truth: truth))
  precondition(imu.hasPrefix("IMU 100 Hz") && imu.contains("7.0 / 360"), imu)
  precondition(page(.sensors(row, bench: nil, callouts: callouts)).contains(bumper.name))
  precondition(page(.counters(["b": "2", "a": "1"])).hasPrefix("a"))
  precondition(page(.power(Electrical())).hasPrefix(L.inspectorPowerEpoch))

  // In a robot run the motion processor's outputs are the live sample's.
  row.ns = 100_000
  row.duty = (-0.25, 0.5)
  let outputs = McuOutputs(bench: nil, sample: row)
  precondition(outputs.ticks == 7_200 && outputs.duty == [-0.25, 0.5] && outputs.bumper == 2)
  precondition(McuOutputs(bench: nil, sample: nil) == McuOutputs())
  precondition(["r0", "xpsr", "usart1.sr"].map(registerTitle) == ["R0", "xPSR", "USART1 · SR"])
  let angles = [Units.degrees(-348 * .pi / 180), Units.degrees(-.pi), Units.metres(-0.001), Units.analyzerMilliseconds(72_000)]
  precondition(angles == ["12.0", "180.0", "0.00", "1.000"], "\(angles)")
  print("FINISHED_ROWS_OK column, joints and pages of the library")
}
