// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One value for the drawing, its help and VoiceOver. Compact values can use
/// two lines within the existing row. The name stays the accessibility label.
struct TwinReading: Equatable {
  enum State { case normal, alert, noSignal, notModelled }
  let state: State
  let text: String
  let detail: String
  let rate: String?

  init(_ text: String, _ state: State = .normal, detail: String? = nil, rate: String? = nil) {
    self.state = state
    self.text = text
    self.detail = detail ?? text
    self.rate = rate
  }

  static let none = TwinReading(Strings.noSignal, .noSignal)
  static let notModelled = TwinReading(Strings.notModelled, .notModelled)
}

struct TelemetryTile: Identifiable {
  let title: String
  let value: String?
  let note: String
  var help: String? = nil
  var unavailable = Strings.noSignal
  var id: String { title }
  var accessible: String { "\(value ?? unavailable), \(note)" }
}

/// Both parts of the inspector use one sample. The existing position and
/// scanner lines still work with an older runtime. Their history can outlive
/// the run, so only accept it while the run is active.
struct RobotReadings {
  let sample: RobotLiveV1?
  /// The MCU bench publishes no live sample; its own reply stands in.
  private let bench: Snapshot?
  private let signals: SignalInfo?
  private let pose: (x: Double, y: Double, yaw: Double)?
  private let scanner: ScannerState?
  private let rays: UInt64
  private let drdy: Int
  private let imu: TwinReading

  init(
    api: TraceLibrary? = TraceLibrary.bundled, running: Bool, sample: RobotLiveV1?, pose: (x: Double, y: Double, yaw: Double, rays: Int)? = nil,
    scanner: ScannerState? = nil, rays: Int = 0, drdy: Int = 0, bench: Snapshot? = nil
  ) {
    self.bench = running ? bench : nil
    self.sample = running ? sample : nil
    self.signals = self.sample.flatMap { api?.signals($0) }
    self.pose = self.sample.map { ($0.x, $0.y, $0.yaw) }
      ?? (running ? pose.map { ($0.x, $0.y, $0.yaw) } : nil)
    if let row = self.sample, let sig = self.signals {
      self.scanner = sig.lidar == 0 ? nil : (sig.lidar == 2 ? .turning(rpm: row.rpm) : .stopped)
      self.rays = sig.rays
    } else {
      self.scanner = running ? scanner : nil
      self.rays = running && scanner != .stopped ? UInt64(rays) : 0
    }
    self.drdy = running ? drdy : 0
    self.imu = Self.imuReading(self.signals)
  }

  private var lidar: TwinReading {
    switch scanner {
    case .turning(let rpm):
      return TwinReading(String(format: "%.1f Hz · ", rpm / 60) + String(localized: "active"))
    case .stopped: return TwinReading(String(localized: "stopped"))
    case nil: return sample == nil && bench == nil ? .none : .notModelled
    }
  }

  /// Closed bumper switches, bit 0 left and bit 1 right.
  var bumperContact: UInt32? {
    sample?.bumper ?? bench?.sensors.map { UInt32(truncatingIfNeeded: $0.bumper) }
  }

  private func benchReading(_ callout: TwinCallout, _ state: Snapshot) -> TwinReading {
    switch callout.kind {
    case .lidar: return lidar
    case .dock, .wall: return .notModelled
    case .cliff(let id):
      let order = ["cliff_lf", "cliff_rf", "cliff_lb", "cliff_rb"]
      guard let i = order.firstIndex(of: id), let io = state.sensors else { return .notModelled }
      let drop = io.cliff >> i & 1 != 0
      return TwinReading(drop ? String(localized: "drop") : String(localized: "floor"), drop ? .alert : .normal)
    case .bumper:
      guard let io = state.sensors else { return .notModelled }
      let open = String(localized: "open"), closed = String(localized: "closed")
      let left = io.bumper & 1 == 0 ? open : closed
      let right = io.bumper & 2 == 0 ? open : closed
      return TwinReading("L \(left) R \(right)", io.bumper != 0 ? .alert : .normal)
    case .wheel(let id):
      let i = id == "wheel_left" ? 0 : id == "wheel_right" ? 1 : 2
      guard i < 2, let m = state.motion else { return .notModelled }
      let direction: UInt32 = m.wheels[i] > 0 ? 1 : m.wheels[i] < 0 ? 2 : 0
      return wheel(direction, m.wheels[i], m.duty[i], m.pulses[i])
    case .imu:
      guard let m = state.motion, m.imuG.count == 3, m.imuA.count == 3 else { return .notModelled }
      let g = String(format: "%.4f %.4f %.4f", m.imuG[0], m.imuG[1], m.imuG[2])
      let a = String(format: "%.4f %.4f %.4f", m.imuA[0], m.imuA[1], m.imuA[2])
      return TwinReading(
        String(format: "ω z %.2f\na z %.1f", m.imuG[2], m.imuA[2]),
        detail: String(localized: "Gyro X Y Z \(g) rad/s, acceleration X Y Z \(a) m/s², \(state.edges) DRDY edges"))
    }
  }

  func reading(_ callout: TwinCallout) -> TwinReading {
    if let bench { return benchReading(callout, bench) }
    guard let row = sample, let sig = signals else {
      if case .lidar = callout.kind { return lidar }
      return .none
    }
    switch callout.kind {
    case .lidar: return lidar
    case .dock:
      guard sig.ir != 0 else { return .notModelled }
      let labels = sig.masks.map { String($0, radix: 16, uppercase: true) }
      let text = "L \(labels[0]) · T \(labels[1]) · R \(labels[2])"
      let sectors = [
        String(localized: "inner left"), String(localized: "inner right"),
        String(localized: "outer left"), String(localized: "outer right"),
      ]
      let beams = sig.sectors.map { visible in
        let names = sectors.indices.compactMap { i in visible[i] != 0 ? sectors[i] : nil }
        return names.isEmpty ? String(localized: "dark") : names.joined(separator: ", ")
      }
      func state(_ code: UInt32) -> String {
        switch code {
        case 1: return String(localized: "no")
        case 2: return String(localized: "yes")
        default: return String(localized: "unknown")
        }
      }
      let ir = String(localized:
        "Visible IR sectors (hex masks). Left \(beams[0]). Top \(beams[1]). Right \(beams[2]).")
      let source = String(localized: "Pad contact: \(state(sig.seated)). Pilot: \(state(sig.pilot)).")
      let battery = String(localized: "Rated voltage: \(state(sig.rated)). Battery charging: \(state(sig.charging)).")
      return TwinReading(text, detail: [ir, source, battery].joined(separator: " "))
    case .cliff(let id):
      let (i, code): (Int, UInt16)
      switch id {
      case "cliff_lf": (i, code) = (0, row.cliffFL)
      case "cliff_rf": (i, code) = (1, row.cliffFR)
      case "cliff_lb": (i, code) = (2, row.cliffSL)
      case "cliff_rb": (i, code) = (3, row.cliffSR)
      default: return .notModelled
      }
      let reading = sig.cliff[i]
      guard reading != 0 else { return .notModelled }
      guard reading != 1 else { return .none }
      let drop = reading == 3
      let state = drop ? String(localized: "drop") : String(localized: "floor")
      let level = sig.cliffADC != 0 ? "ADC \(code)" : "bit \(drop ? 1 : 0)"
      return TwinReading("\(state) · \(level)", drop ? .alert : .normal)
    case .wall:
      guard sig.wall != 0 else { return .notModelled }
      guard sig.wall == 2 else { return .none }
      let selection = sig.wallSelected != 0 ? String(localized: "selected") : String(localized: "not selected")
      let code = "ADC \(row.wall)"
      return TwinReading(code, detail: String(localized: "\(code) in the wall phase. PA0 is \(selection)."))
    case .bumper:
      let open = String(localized: "open"), closed = String(localized: "closed")
      let left = sig.bumperL == 0 ? open : closed
      let right = sig.bumperR == 0 ? open : closed
      let travel = String(format: "%.2f mm", row.travelMM)
      return TwinReading(
        "L \(left) R \(right)\n\(travel)", sig.bumperL != 0 || sig.bumperR != 0 ? .alert : .normal,
        detail: String(localized: "Left \(left), right \(right), shell travel \(travel)"))
    case .wheel(let id):
      switch id {
      case "wheel_left": return wheel(sig.wheelL, row.rimL, row.dutyL, row.pulsesL)
      case "wheel_right": return wheel(sig.wheelR, row.rimR, row.dutyR, row.pulsesR)
      default: return .notModelled
      }
    case .imu: return imu
    }
  }

  private func wheel(_ direction: UInt32, _ rim: Double, _ duty: Double, _ pulses: UInt64) -> TwinReading {
    let motion = direction == 1 ? String(localized: "forward") :
      direction == 2 ? String(localized: "reverse") : String(localized: "stopped")
    let speed = String(format: abs(rim) < 0.1 ? "%+.1f mm/s" : "%+.0f mm/s", rim * 1000)
    let command = String(format: "%.1f%%", duty * 100)
    let count = String(localized: "\(String(pulses)) pulses")
    return TwinReading(
      "\(speed) \(command)\n\(count)",
      detail: String(localized: "Rim speed \(speed) (\(motion)), \(count), commanded duty \(command)"))
  }

  private static func imuReading(_ sample: SignalInfo?) -> TwinReading {
    guard let s = sample, s.imu != 0 else { return .none }
    let rate = "\(s.imuHz) Hz"
    let gyro = [s.gyroX, s.gyroY, s.gyroZ]
    let accel = [s.accelX, s.accelY, s.accelZ]
    // At the minimum inspector width there are 18 monospace characters
    // per line. Use at most five per signed axis, keeping full units and
    // four decimal places in help and VoiceOver.
    func compact(_ symbol: String, _ vector: [Double]) -> String {
      let xyz = vector.map { x in
        let digits = abs(x) < 10 ? 2 : 1
        return x.formatted(.number.locale(Locale(identifier: "en_US_POSIX")).precision(.fractionLength(0...digits)))
      }.joined(separator: " ")
      return symbol + (xyz.count > 16 ? "" : " ") + xyz
    }
    let g = String(format: "%.4f %.4f %.4f", s.gyroX, s.gyroY, s.gyroZ)
    let a = String(format: "%.4f %.4f %.4f", s.accelX, s.accelY, s.accelZ)
    let detail = String(localized: "Gyro X Y Z \(g) rad/s, acceleration X Y Z \(a) m/s², \(rate)")
    let angular = compact("ω", gyro), linear = compact("a", accel)
    return TwinReading("\(angular)\n\(linear)", detail: detail, rate: rate)
  }

  private var benchTiles: [TelemetryTile] {
    let m = bench?.motion
    let yaw = pose.map { String(format: "Yaw %.1f°", $0.yaw * 180 / .pi) } ?? "X · Y · Yaw"
    return [
      TelemetryTile(
        title: String(localized: "Position"),
        value: pose.map { String(format: "%.2f · %.2f m", $0.x, $0.y) }, note: yaw),
      TelemetryTile(
        title: String(localized: "Velocity"),
        value: m.map { String(format: "%.0f · %.3f", ($0.wheels[0] + $0.wheels[1]) * 500, $0.imuG[2]) },
        note: "mm/s · rad/s"),
      TelemetryTile(
        title: String(localized: "Motors PWM"),
        value: m.map { String(format: "%.1f / %.1f", $0.duty[0] * 100, $0.duty[1] * 100) },
        note: String(localized: "left / right, %")),
      TelemetryTile(
        title: String(localized: "Encoders"), value: m.map { "\($0.pulses[0]) / \($0.pulses[1])" },
        note: String(localized: "pulses · left / right")),
      TelemetryTile(
        title: String(localized: "IMU · SPI2"), value: m.map { String(format: "%.4f", $0.imuG[2]) },
        note: "Z rad/s · DRDY \(bench?.edges ?? 0)"),
      TelemetryTile(
        title: String(localized: "Lidar"),
        value: scanner == nil ? nil : String(localized: "\(rays) rays"),
        note: scanner == nil ? String(localized: "no house") : lidar.text,
        unavailable: Strings.notModelled),
    ]
  }

  var tiles: [TelemetryTile] {
    if bench != nil { return benchTiles }
    let position = pose.map { String(format: "%.2f · %.2f m", $0.x, $0.y) }
    let yaw = pose.map { String(format: "Yaw %.1f°", $0.yaw * 180 / .pi) } ?? "X · Y · Yaw"
    let velocity = sample.map { String(format: "%.0f · %.3f", $0.forward * 1000, $0.yawRate) }
    let duty = sample.map { String(format: "%.1f / %.1f", $0.dutyL * 100, $0.dutyR * 100) }
    let pulses = sample.map { s in
      let pair = "\(s.pulsesL)/\(s.pulsesR)"
      // Seven digits on both sides still fit one line in the narrowest tile.
      return (14...15).contains(pair.count) ? pair : "\(s.pulsesL) / \(s.pulsesR)"
    }
    let z = signals.flatMap { $0.imu != 0 ? String(format: "%.4f", $0.gyroZ) : nil }
    let imuNote = imu.rate.map { signals?.sil == 1 ? "Z rad/s · \($0)" : "Z rad/s · DRDY \($0)" }
      ?? "Z rad/s · DRDY"
    let trace = drdy > 0 ? "\n" + String(localized: "DRDY edges: \(drdy)") : ""
    let lidarValue = (rays > 0 || scanner != nil) ? String(localized: "\(rays) rays") : nil
    return [
      TelemetryTile(title: String(localized: "Position"), value: position, note: yaw),
      TelemetryTile(
        title: String(localized: "Velocity"), value: velocity, note: "mm/s · rad/s",
        help: String(localized: "Physics truth. Forward speed of the body in mm/s and yaw rate in rad/s.")),
      TelemetryTile(title: String(localized: "Motors PWM"), value: duty, note: String(localized: "left / right, %")),
      TelemetryTile(title: String(localized: "Encoders"), value: pulses, note: String(localized: "pulses · left / right")),
      TelemetryTile(title: String(localized: "IMU · SPI2"), value: z, note: imuNote, help: imu.detail + trace),
      TelemetryTile(title: String(localized: "Lidar · R16"), value: lidarValue,
        note: scanner == nil ? String(localized: "Hz · state") : lidar.text,
        unavailable: lidar.state == .notModelled ? Strings.notModelled : Strings.noSignal),
    ]
  }
}
