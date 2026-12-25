// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Exercise the actual S50 description, including the different left and
/// right label orders. A floor with a low ADC value is a valid dark phase.
func checkRobotLiveFormatting(api: TraceLibrary, runtime: URL) throws {
  let callouts = try RobotCatalog.read(library: runtime)[0].geometry.callouts()
  precondition(callouts.count == 11)
  func values(_ readings: RobotReadings) -> [String: TwinReading] {
    Dictionary(uniqueKeysWithValues: callouts.map { ($0.name, readings.reading($0)) })
  }

  var s = RobotLiveV1(abi: 1)
  s.flags = 0xF00 | 1 | 2 | 4 | 8 | 16 | 32 | 64
  s.x = 1.25
  s.y = -4.5
  s.yaw = .pi / 2
  s.rpm = 300
  s.rays = 17
  s.forward = -0.245
  s.yawRate = 0.875
  s.cliff = 0b1010
  s.cliffFL = 2300
  s.cliffFR = 301
  s.cliffSL = 300
  s.cliffSR = 302
  s.wall = 1794
  s.bumper = 2
  s.travelMM = 4.75
  s.rimL = 0.125
  s.rimR = -0.25
  s.dutyL = -0.25
  s.dutyR = 0.5
  s.pulsesL = 123456
  s.pulsesR = 654321
  s.imuHz = 100
  s.rawGX = 1024
  s.rawGY = -512
  s.rawGZ = -1024
  s.rawAX = -2048
  s.rawAY = 1024
  s.rawAZ = 16384

  let pose = (x: 2.0, y: 3.0, yaw: 0.0)
  let live = RobotReadings(api: api, running: true, sample: s, pose: pose, scanner: .turning(rpm: 120), rays: 91)
  let byName = values(live)
  precondition(byName["Cliff front-left"]?.text == "floor · ADC 2300")
  precondition(byName["Cliff front-right"] == TwinReading("drop · ADC 301", .alert))
  precondition(byName["Cliff side-left"] == TwinReading("floor · ADC 300"))
  precondition(byName["Cliff side-right"] == TwinReading("drop · ADC 302", .alert))
  precondition(byName["Dock IR ×3"] == TwinReading.notModelled && TwinReading.notModelled.text == "not modelled")
  precondition(byName["Bumper"]?.state == .alert && byName["Bumper"]?.text == "L open R closed\n4.75 mm")
  precondition(byName["Wall follow"]?.text == "ADC 1794")
  precondition(byName["Left wheel"]?.text == "+125 mm/s -25.0 %\n123456 pulses")
  precondition(byName["Right wheel"]?.text == "-250 mm/s 50.0 %\n654321 pulses")
  precondition(byName["Left wheel"]!.detail.contains("forward") && byName["Right wheel"]!.detail.contains("reverse"))
  var dock = s
  dock.flags |= 0x0231_1000
  let aligned = values(RobotReadings(api: api, running: true, sample: dock))["Dock IR ×3"]!
  precondition(aligned.text == "L 1 · T 3 · R 2" && aligned.state == .normal)
  precondition(aligned.detail.contains("Top inner left, inner right"))
  precondition(aligned.detail.contains("Pad contact: unknown") && aligned.detail.contains("Battery charging: unknown"))
  dock.flags |= 0x0000_e000
  let pilot = values(RobotReadings(api: api, running: true, sample: dock))["Dock IR ×3"]!
  precondition(pilot.detail.contains("Pad contact: yes. Pilot: yes."))
  precondition(pilot.detail.contains("Rated voltage: no. Battery charging: no."))
  dock.flags = 0x1000_7000
  let full = values(RobotReadings(api: api, running: true, sample: dock))["Dock IR ×3"]!
  precondition(full.detail.contains("Rated voltage: yes. Battery charging: no."))
  dock.flags |= 0x2000_0000
  let charging = values(RobotReadings(api: api, running: true, sample: dock))["Dock IR ×3"]!
  precondition(charging.detail.contains("Battery charging: yes."))
  print("ROBOT_SIGNALS_OK 208 bytes, unknown, pilot, rated and positive battery current")
  dock.flags = 0x1000
  let dark = values(RobotReadings(api: api, running: true, sample: dock))["Dock IR ×3"]!
  precondition(dark.text == "L 0 · T 0 · R 0" && dark.detail.contains("dark"))
  dock.flags = 0x0FA4_1000
  precondition(values(RobotReadings(api: api, running: true, sample: dock))["Dock IR ×3"]?.text == "L 4 · T A · R F")
  precondition(values(RobotReadings(api: api, running: false, sample: dock))["Dock IR ×3"] == TwinReading.none)
  let imu = byName["IMU"]!
  precondition(imu.text == "ω 1.09 -0.55 -1.09\na -1.23 0.61 9.81" && imu.rate == "100 Hz")
  precondition(imu.detail.contains("rad/s") && imu.detail.contains("m/s²"))
  precondition(byName["LiDAR"]?.text == "300 rpm · active")
  let tiles = live.tiles
  precondition(tiles.map(\.value) == [
    "1.25 · -4.50 m", "-245 · 0.88", "-25.0 / 50.0", "123456 / 654321", "-1.09", "17 rays",
  ])
  precondition(tiles[0].note == "Yaw 90.0°" && tiles[1].help == L.telemetryPhysicsTruth)
  precondition(tiles[4].note == "Z rad/s · DRDY 100 Hz" && tiles[4].help == imu.detail)
  precondition(tiles.allSatisfy { !$0.accessible.contains(L.sensorValueNoSignal) })

  let stopped = RobotReadings(api: api, running: false, sample: s, pose: pose, scanner: .turning(rpm: 120), rays: 18, drdy: 9)
  for empty in [stopped, RobotReadings(api: api, running: true, sample: nil)] {
    precondition(values(empty).values.allSatisfy { $0 == .none })
    precondition(empty.tiles.allSatisfy { $0.value == nil })
  }
  let older = RobotReadings(api: api, running: true, sample: nil, pose: pose, scanner: .stopped)
  precondition(older.tiles[0].value == "2.00 · 3.00 m" && older.tiles.last?.note == "stopped")
  precondition(values(older)["LiDAR"]?.text == "stopped")

  // At minimum inspector width, 18 characters fit a callout line and
  // 15 fit a tile. The full values remain in the accessibility text.
  s.rawGX = .min
  s.rawGY = .min
  s.rawGZ = .min
  s.dutyL = -1
  s.dutyR = -1
  s.pulsesL = 1_234_567
  s.pulsesR = 7_654_321
  let narrow = RobotReadings(api: api, running: true, sample: s)
  let lines = values(narrow).values.flatMap { $0.text.split(separator: "\n") }
  precondition(lines.allSatisfy { $0.count <= 18 })
  precondition(narrow.tiles[2].value == "-100.0 / -100.0")
  precondition(narrow.tiles[3].value == "1234567/7654321")
  precondition(narrow.tiles.allSatisfy { ($0.value?.count ?? 0) <= 15 })

  s.flags = 0xF00 | 4 | 64
  s.bumper = 0
  let headless = RobotReadings(api: api, running: true, sample: s, scanner: .turning(rpm: 120), rays: 91)
  let early = values(headless)
  precondition(early["LiDAR"] == TwinReading.notModelled)
  precondition(headless.tiles.last?.value == nil && headless.tiles.last?.unavailable == L.sensorValueNotModelled)
  precondition(early["IMU"] == TwinReading.none && early["Wall follow"] == TwinReading.none)
  precondition(early["Bumper"]?.state == .normal)
  s.flags = 0xB00 | 128
  let sil = values(RobotReadings(api: api, running: true, sample: s))
  precondition(sil["Cliff front-right"]?.text == "drop · bit 1")
  precondition(sil["Cliff front-left"]?.text == "floor · bit 0")
  precondition(sil["Cliff side-left"] == TwinReading.notModelled && sil["Wall follow"] == TwinReading.notModelled)
  // A heading is within half a turn either way, and no zero has a minus.
  let shown = [
    Units.degrees(-348 * .pi / 180), Units.degrees(-.pi), Units.degrees(3 * .pi / 2),
    Units.millimetresPerSecond(-0.0001), Units.millimetresPerSecond(-0.0001, signed: true),
    Units.percent(-0.0001), Units.radiansPerSecond(-0.001), Units.metres(-0.001),
    Units.millimetresPerSecond(-0.012), Units.analyzerMilliseconds(72_000, zero: 72_001),
    Units.analyzerMilliseconds(180_036_000, zero: 179_964_000),
  ]
  precondition(shown == ["12.0", "180.0", "-90.0", "0", "+0", "0.0", "0.00", "0.00", "-12", "0.000", "1.000"], "\(shown)")

  // In a robot run the motion processor's outputs are the live sample's.
  s.ticks = 7_200
  s.dutyL = -0.25
  s.dutyR = 0.5
  s.bumper = 2
  let outputs = McuOutputs(bench: nil, sample: s)
  precondition(outputs.ticks == 7_200 && outputs.duty == [-0.25, 0.5] && outputs.bumper == 2)
  precondition(McuOutputs(bench: nil, sample: nil) == McuOutputs())
  print("ROBOT_LIVE_FORMATTING_OK 11 callouts, 6 tiles, signed wheels, ADC phases, SIL, missing models, stop")
}
