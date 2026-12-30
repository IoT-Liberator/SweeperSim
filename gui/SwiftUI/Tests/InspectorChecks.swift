// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The pages of gui/shared/data/inspector-sample.json, which the other apps'
/// inspector is held to as well, read the same here.
func checkInspectorSample(api: TraceLibrary) throws {
  let data = try Data(contentsOf: URL(fileURLWithPath: "gui/shared/data/inspector-sample.json"))
  let sample = try JSONSerialization.jsonObject(with: data) as! [String: [[String: Any]]]
  func number(_ row: [String: Any], _ key: String) -> Double { (row[key] as? NSNumber)?.doubleValue ?? 0 }
  func list(_ row: [String: Any], _ key: String, _ i: Int) -> Double { (row[key] as? [NSNumber])?[i].doubleValue ?? 0 }
  func physics(_ v: [String: Any]) -> PhysicsV1 {
    var s = PhysicsV1()
    s.ticks = UInt64(number(v, "ns")) * 72 / 1000
    (s.pitch, s.roll, s.yawRate) = (number(v, "pitch"), number(v, "roll"), number(v, "yaw_rate"))
    (s.bumper, s.cap, s.swivel, s.roller) = (number(v, "bumper"), number(v, "cap"), number(v, "swivel"), number(v, "roller"))
    (s.rpm, s.head, s.flags) = (number(v, "rpm"), number(v, "head"), UInt32(number(v, "flags")))
    (s.angleL, s.angleR) = (list(v, "angle", 0), list(v, "angle", 1))
    (s.speedL, s.speedR) = (list(v, "speed", 0), list(v, "speed", 1))
    (s.loadL, s.loadR) = (list(v, "load", 0), list(v, "load", 1))
    (s.suspensionL, s.suspensionR) = (list(v, "suspension", 0), list(v, "suspension", 1))
    if v["accel"] != nil { (s.accelX, s.accelY, s.accelZ) = (list(v, "accel", 0), list(v, "accel", 1), list(v, "accel", 2)) }
    return s
  }
  func live(_ v: [String: Any]) -> RobotLiveV1 {
    var row = RobotLiveV1(abi: 1)
    row.sequence = UInt64(number(v, "sequence"))
    row.flags = UInt32(number(v, "flags"))
    (row.x, row.y, row.yaw) = (number(v, "x"), number(v, "y"), number(v, "yaw"))
    (row.forward, row.yawRate, row.travelMM, row.rpm) = (number(v, "forward"), number(v, "yaw_rate"), number(v, "travel_mm"), number(v, "rpm"))
    if row.sequence != 0 {
      (row.rimL, row.rimR) = (list(v, "rim", 0), list(v, "rim", 1))
      (row.dutyL, row.dutyR) = (list(v, "duty", 0), list(v, "duty", 1))
      (row.pulsesL, row.pulsesR) = (UInt64(list(v, "pulses", 0)), UInt64(list(v, "pulses", 1)))
      (row.rawGX, row.rawGY, row.rawGZ) = (Int16(list(v, "raw_gyro", 0)), Int16(list(v, "raw_gyro", 1)), Int16(list(v, "raw_gyro", 2)))
      (row.rawAX, row.rawAY, row.rawAZ) = (Int16(list(v, "raw_accel", 0)), Int16(list(v, "raw_accel", 1)), Int16(list(v, "raw_accel", 2)))
    }
    (row.imuHz, row.rays) = (UInt32(number(v, "imu_hz")), UInt64(number(v, "rays")))
    return row
  }
  func electrical(_ v: [String: Any]) -> Electrical {
    var e = Electrical()
    (e.epoch, e.flags) = (UInt32(number(v, "epoch")), UInt32(number(v, "flags")))
    (e.count, e.available, e.tick) = (UInt32(number(v, "count")), UInt32(number(v, "available")), UInt64(number(v, "tick")))
    e.values = (0..<18).map { Float(list(v, "values", $0)) }
    e.compass = (v["compass"] as! [[String: Any]]).map { c in
      Electrical.Compass(
        tick: UInt64(number(c, "tick")), ap: UInt64(number(c, "ap")), gain: number(c, "gain"),
        x: Int16(number(c, "x")), y: Int16(number(c, "y")), z: Int16(number(c, "z")),
        address: UInt8(number(c, "addr")), meta: UInt8(number(c, "meta")))
    }
    return e
  }
  precondition(["r0", "xpsr", "usart1.sr"].map(registerTitle) == ["R0", "xPSR", "USART1 · SR"])
  var checked = 0
  for (kind, cases) in sample {
    for test in cases {
      let lidar = test["lidar"] as? Bool ?? true
      let page: String
      switch kind {
      case "chassis":
        page = InspectorPages.chassis(
          count: Int(number(test, "count")), lost: UInt64(number(test, "lost")), events: UInt64(number(test, "events")),
          sample: physics(test["physics"] as! [String: Any]), lidar: lidar)
      case "motors": page = InspectorPages.motion(live(test["live"] as! [String: Any]), lidar: lidar)
      case "imu":
        let row = live(test["live"] as! [String: Any]), t = test["truth"] as! [String: Any]
        var truth = BrushTruth()
        (truth.head, truth.yaw, truth.scannerZ) = (number(t, "head"), number(t, "yaw"), number(t, "scanner_z"))
        (truth.bin, truth.bins) = (number(t, "bin"), UInt32(number(t, "bins")))
        page = InspectorPages.imu(
          row, signals: api.signals(row), sample: (test["physics"] as? [String: Any]).map(physics), truth: truth,
          lidar: lidar)
      case "counters": page = InspectorPages.counters(test["counters"] as! [String: String])
      case "power": page = InspectorPages.power(electrical(test["electrical"] as! [String: Any]))
      default: preconditionFailure("no page \(kind)")
      }
      precondition(page == test["page"] as! String, "\(kind) \(test["name"]!):\n\(page)")
      checked += 1
    }
  }
  print("INSPECTOR_PAGES_OK \(checked) cases")
}
