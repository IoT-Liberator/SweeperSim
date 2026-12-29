// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The electrical channels of a recording, as the view library reads them.
struct Electrical {
  struct Compass {
    var tick: UInt64 = 0, ap: UInt64 = 0
    var gain = 0.0
    var x: Int16 = 0, y: Int16 = 0, z: Int16 = 0
    var address: UInt8 = 0, meta: UInt8 = 0
  }
  var epoch: UInt32 = 0, flags: UInt32 = 0, count: UInt32 = 0, available: UInt32 = 0
  var tick: UInt64 = 0
  var values = [Float](repeating: 0, count: 18)
  var compass = [Compass(), Compass()]

  /// The layout of SweeperSimViewElectricalV1 (view.h).
  static let size = 168

  init() {}
  init(_ bytes: UnsafeRawBufferPointer) {
    func at<T>(_ offset: Int, _ type: T.Type) -> T { bytes.loadUnaligned(fromByteOffset: offset, as: T.self) }
    (epoch, flags, count, available) = (at(8, UInt32.self), at(12, UInt32.self), at(16, UInt32.self), at(20, UInt32.self))
    tick = at(24, UInt64.self)
    values = (0..<18).map { at(32 + 4 * $0, Float.self) }
    compass = (0..<2).map { i in
      let base = 104 + 32 * i
      return Compass(
        tick: at(base, UInt64.self), ap: at(base + 8, UInt64.self), gain: at(base + 16, Double.self),
        x: at(base + 24, Int16.self), y: at(base + 26, Int16.self), z: at(base + 28, Int16.self),
        address: at(base + 30, UInt8.self), meta: at(base + 31, UInt8.self))
    }
  }
}

/// The text of the inspector's pages, as `gui/shared/src/inspector.rs` has them
/// for the other apps; `data/inspector-sample.json` holds both to the same pages.
enum InspectorPages {
  private static func padded(_ text: String, _ width: Int) -> String {
    text + String(repeating: " ", count: max(0, width - text.count))
  }
  private static func right(_ text: String, _ width: Int) -> String {
    String(repeating: " ", count: max(0, width - text.count)) + text
  }
  /// Labelled values, one on a line.
  private static func rows(_ rows: [(String, String)]) -> String {
    rows.map { padded($0.0, 13) + $0.1 }.joined(separator: "\n")
  }

  /// The joints at a step of the physics, under how much of the run it holds.
  static func chassis(count: Int, lost: UInt64, events: UInt64, sample: PhysicsV1, lidar: Bool) -> String {
    var held = "T+\(String(format: "%.4f", Double(sample.ticks) / 72_000_000)) s\n"
    held += "\(L.physicsSamples(n: count))   \(L.physicsSamplesLost(n: Int(clamping: lost)))"
    if events > 0 { held += "   " + L.inspectorEventsLost(n: Int(clamping: events)) }
    if count == 0 { return held + "\n\n" + L.sensorValueNoSignal }
    let joints = Joints(sample, lidar: lidar)
    func line(_ j: Joint) -> String {
      padded(j.label, 16) + right(j.value, 12) + (j.right.map { right($0, 12) } ?? "")
    }
    let block = { (list: [Joint]) in list.map(line).joined(separator: "\n") }
    let head = padded("", 16) + right(L.inspectorLabelLeft, 12) + right(L.inspectorLabelRight, 12)
    return "\(held)\n\n\(block(joints.single))\n\n\(head)\n\(block(joints.paired))"
  }

  /// Where the robot is and how it moves.
  static func motion(_ row: RobotLiveV1?, lidar: Bool) -> String {
    guard let r = row, r.sequence != 0 else { return L.sensorValueNoSignal }
    var all = [
      (L.inspectorLabelPosition, "\(Units.metres(r.x))   \(Units.metres(r.y)) m"),
      (L.inspectorLabelHeading, "\(Units.degrees(r.yaw))°"),
      (L.inspectorLabelVelocity, "\(Units.millimetresPerSecond(r.forward)) mm/s"),
      (L.inspectorLabelYawRate, "\(Units.radiansPerSecond(r.yawRate)) rad/s"),
      (L.inspectorLabelWheelPwm, "\(Units.percent(r.dutyL)) / \(Units.percent(r.dutyR)) %"),
      (L.inspectorLabelRims, "\(Units.millimetresPerSecond(r.rimL)) / \(Units.millimetresPerSecond(r.rimR)) mm/s"),
      (L.inspectorLabelEncoders, "\(r.pulsesL) / \(r.pulsesR)"),
      (L.inspectorLabelTravel, "\(Units.millimetres(r.travelMM)) mm"),
    ]
    if lidar { all.append((L.inspectorLabelLidar, "\(Units.rpm(r.rpm)) rpm")) }
    return rows(all)
  }

  /// The inertial sensor and the scanner. `sample` is the newest step, if any.
  static func imu(_ row: RobotLiveV1?, signals: SignalInfo?, sample: PhysicsV1?, truth: BrushTruth, lidar: Bool) -> String {
    guard let r = row, r.sequence != 0, let signals else { return L.sensorValueNoSignal }
    func raw(_ v: [Int16]) -> String {
      signals.imu == 0 ? L.sensorValueNoSignal : v.map { String($0) }.joined(separator: " ")
    }
    func scanner(_ value: String) -> String { signals.lidar == 0 ? L.sensorValueNotModelled : value }
    let body = sample.map {
      String(format: "%.2f %.2f %.2f m/s²", $0.accelX, $0.accelY, $0.accelZ)
    }
    let head = r.imuHz > 0 ? "IMU \(r.imuHz) Hz" : "IMU"
    var all = [
      (L.inspectorLabelGyroscope, raw([r.rawGX, r.rawGY, r.rawGZ])),
      (L.inspectorLabelAcceleration, raw([r.rawAX, r.rawAY, r.rawAZ])),
      (L.inspectorLabelBody, body ?? L.sensorValueNoSignal),
    ]
    if lidar {
      all += [
        (L.inspectorLabelLidar, scanner("\(Units.rpm(r.rpm)) rpm · \(L.telemetryRays(n: Int(clamping: r.rays)))")),
        (L.inspectorLabelBearing, scanner("\(Units.degrees(truth.head + truth.yaw))°")),
        (L.inspectorLabelPlane, scanner(String(format: "%.4f m", truth.scannerZ))),
        (L.inspectorLabelBin, scanner(String(format: "%.1f / %u", truth.bin, truth.bins))),
      ]
    }
    return head + "\n" + rows(all)
  }

  /// Every sensor of the drawing with what it reads.
  static func sensors(_ callouts: [TwinCallout], _ reading: (TwinCallout) -> String) -> String {
    callouts.map { padded($0.name, 20) + "  " + reading($0).replacingOccurrences(of: "\n", with: "  ") + "\n" }.joined()
  }

  /// What the engine and the chips of a run count.
  static func counters(_ counters: [String: String]) -> String {
    if counters.isEmpty { return L.inspectorNoCounters }
    return counters.sorted { $0.key < $1.key }.map { padded($0.key, 20) + "  " + $0.value }.joined(separator: "\n")
  }

  /// The registers of an MCU alone and what it has counted.
  static func registers(_ state: BenchState?) -> String {
    let registers = state?.registers ?? [:]
    func hex(_ name: String) -> String { registers[name].map { String(format: "0x%08X", $0) } ?? "—" }
    var lines = coreRegisters.map { padded($0 == "xpsr" ? "xPSR" : $0.uppercased(), 12) + "  " + hex($0) }
    if registers["vtor"] != nil { lines.append(padded("VTOR", 12) + "  " + hex("vtor")) }
    if let state, !registers.isEmpty {
      for (label, value) in [
        (L.mcuReportReplies, state.replies), (L.mcuReportImuBytes, state.dataBytes), ("DRDY", state.edges),
      ] {
        lines.append(padded(label, 12) + "  \(value)")
      }
    }
    return lines.joined(separator: "\n")
  }

  /// Power, battery, dock and compass as the last record has them.
  static func power(_ e: Electrical) -> String {
    let v = e.values.map(Double.init)
    func f(_ format: String, _ value: Double) -> String { String(format: format, value) }
    var text = "\(L.inspectorPowerEpoch) \(e.epoch) · \(L.physicsSamples(n: Int(e.count))) · \(L.termMcu) T+\(f("%.3f", Double(e.tick) / 72_000_000)) s"
    func line(_ label: String, _ value: String) { text += "\n" + padded(label, 12) + value }
    if e.available & 1 != 0 {
      line(L.inspectorLabelWheelPwm, "\(Units.percent(v[0])) / \(Units.percent(v[1])) %")
      if e.flags & 1 != 0 { line(L.inspectorPowerFan, f("%.0f Hz", v[10])) }
      if e.flags & 2 != 0 { line(L.inspectorPowerMotorLoad, f("%.3f A", v[11])) }
      if e.flags & 8 != 0 {
        line(L.inspectorPowerBattery, "\(f("%.2f V", v[12]))   \(f("%.3f A", v[13]))   \(f("%.1f %%", Double(e.values[14] * 100)))")
        line(L.inspectorPowerDockInput, "\(f("%.2f V", v[15]))   \(f("%.3f A", v[16]))")
        text += "\n"
        for (bit, label) in [
          (4, L.inspectorPowerSeated), (5, L.inspectorPowerRated), (6, L.inspectorPowerGate),
          (7, L.inspectorPowerPilot), (9, L.inspectorPowerCut),
        ] {
          text += "\(label) \(e.flags & (1 << bit) != 0 ? L.inspectorPowerOn : L.inspectorPowerOff)  "
        }
        if e.flags & 256 != 0 { line(L.inspectorPowerDetector, f("%.2f V", v[17])) }
      }
    }
    for (i, m) in e.compass.enumerated() {
      text += "\n\nQMC \(i)  "
      if e.available & (2 << i) == 0 {
        text += L.inspectorPowerNoReads
        continue
      }
      text += "\(String(format: "0x%02X", m.address)) · MCU \(f("%.3f", Double(m.tick) / 72_000_000)) s · AP \(f("%.3f", Double(m.ap) / 24e6)) s\n"
      if m.meta & 64 != 0 {
        text += L.inspectorPowerSelfTest
      } else if m.meta & 2 != 0 {
        text += L.inspectorPowerOverflow
      } else if m.meta & 99 == 33 {
        let field = [m.x, m.y, m.z].map { f("%.2f", Double($0) / m.gain) }
        text += "XYZ  \(field.joined(separator: "  ")) µT"
      } else {
        text += L.inspectorPowerNoFreshField
      }
      text += "\n\(L.inspectorPowerRaw)  \(m.x)  \(m.y)  \(m.z)"
    }
    return text
  }
}
