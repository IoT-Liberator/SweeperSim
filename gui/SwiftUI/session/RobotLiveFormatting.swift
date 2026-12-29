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

  static let none = TwinReading(L.sensorValueNoSignal, .noSignal)
  static let notModelled = TwinReading(L.sensorValueNotModelled, .notModelled)
}

struct TelemetryTile: Identifiable {
  let title: String
  let value: String?
  let note: String
  var help: String? = nil
  var unavailable = L.sensorValueNoSignal
  var id: String { title }
  var accessible: String { "\(value ?? unavailable), \(note)" }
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
  init(bench: BenchState?, sample: RobotLiveV1?) {
    if let bench {
      ticks = bench.ticks
      if bench.moves { (duty, bumper) = (bench.duty, bench.bumper) }
    } else if let sample {
      (ticks, duty, bumper) = (sample.ticks, [sample.dutyL, sample.dutyR], sample.bumper)
    }
  }
}

/// One line of the joints: a value, or a left and a right one.
struct Joint: Equatable {
  let label: String
  let value: String
  var right: String? = nil
}

/// The joints of one physics step, in the units of the plots, as
/// `gui/shared/src/column.rs` has them for the other apps.
struct Joints {
  let single: [Joint]
  let paired: [Joint]

  /// A robot without a scanner has no lines for one.
  init(_ s: PhysicsV1, lidar: Bool) {
    func angle(_ radians: Double) -> String { Units.degrees(radians) }
    func tilt(_ radians: Double) -> String { Units.fixed(radians * 180 / .pi, 2) }
    // Inward is positive, as on the plots.
    func travel(_ metres: Double) -> String { Units.fixed(-metres * 1000, 2) }
    func one(_ label: String, _ unit: String, _ value: String?) -> Joint {
      Joint(label: "\(label) \(unit)", value: value ?? L.sensorValueNotModelled)
    }
    func pair(_ label: String, _ unit: String, _ l: Double, _ r: Double, _ text: (Double) -> String) -> Joint {
      Joint(label: "\(label) \(unit)", value: text(l), right: text(r))
    }
    var all = [
      one(L.inspectorLabelPitch, "°", tilt(s.pitch)),
      one(L.inspectorLabelRoll, "°", tilt(s.roll)),
      one(L.inspectorLabelYawRate, "rad/s", Units.radiansPerSecond(s.yawRate)),
      one(L.inspectorLabelBumper, "mm", travel(s.bumper)),
      one(L.inspectorLabelCastor, "°", angle(s.swivel)),
      one(L.inspectorLabelRoller, "°", s.hasRoller ? angle(s.roller) : nil),
    ]
    if lidar {
      // It stands on the bumper's side of the list.
      all.insert(one(L.inspectorLabelScannerCap, "mm", s.hasCap ? travel(s.cap) : nil), at: 4)
      all.append(one(L.inspectorLabelLidar, "rpm", s.hasHead ? Units.rpm(s.rpm) : nil))
      all.append(one(L.inspectorLabelBearing, "°", s.hasHead ? angle(s.head) : nil))
    }
    single = all
    paired = [
      pair(L.inspectorLabelAngle, "°", s.angleL, s.angleR, angle),
      pair(L.inspectorLabelSpeed, "rpm", s.speedL, s.speedR) { Units.fixed($0 * 30 / .pi, 1) },
      pair(L.inspectorLabelLoad, "N", s.loadL, s.loadR) { Units.fixed($0, 2) },
      pair(L.inspectorLabelSprings, "mm", s.suspensionL, s.suspensionR) { Units.fixed($0 * 1000, 2) },
    ]
  }
}

/// Both parts of the inspector use one sample. Without one, the position and
/// scanner lines come from the run's poses and signals. Its history can outlive
/// the run, so only accept it while the run is active.
struct RobotReadings {
  let sample: RobotLiveV1?
  /// The MCU bench's own reply, which stands in while there is no sample.
  private let bench: BenchState?
  /// The data-ready edges an MCU alone counts.
  private let benchEdges: UInt64?
  private let signals: SignalInfo?
  private let pose: (x: Double, y: Double, yaw: Double)?
  private let scanner: ScannerState?
  private let rays: UInt64
  private let drdy: Int
  private let imu: TwinReading
  /// The bus of the IMU; nil where the board does not name it.
  private let imuBus: String?
  /// The robot has a scanner.
  private let hasLidar: Bool

  init(
    api: TraceLibrary? = TraceLibrary.bundled, running: Bool, sample: RobotLiveV1?, pose: (x: Double, y: Double, yaw: Double)? = nil,
    scanner: ScannerState? = nil, rays: Int = 0, drdy: Int = 0, bench: BenchState? = nil, imuBus: String?, lidar: Bool
  ) {
    self.imuBus = imuBus
    hasLidar = lidar
    self.sample = running ? sample.flatMap { $0.sequence == 0 ? nil : $0 } : nil
    self.bench = running && self.sample == nil ? bench : nil
    benchEdges = running ? bench?.edges : nil
    self.signals = self.sample.flatMap { api?.signals($0) }
    // Where an MCU alone stands is told by its own row, also after a placing
    // that no step of the physics follows.
    let placed = bench == nil ? nil : pose
    self.pose = running
      ? (placed ?? self.sample.map { ($0.x, $0.y, $0.yaw) } ?? pose).map { ($0.x, $0.y, $0.yaw) } : nil
    if let row = self.sample, let sig = self.signals {
      self.scanner = sig.lidar == 0 ? nil : (sig.lidar == 2 ? .turning(rpm: row.rpm) : .stopped)
      self.rays = bench == nil ? sig.rays : UInt64(rays)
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
      return TwinReading(L.telemetryLidarActive(rpm: Units.rpm(rpm)))
    case .stopped: return TwinReading(L.sensorValueStopped)
    case nil: return sample == nil && bench == nil ? .none : .notModelled
    }
  }

  /// Closed bumper switches, bit 0 left and bit 1 right.
  var bumperContact: UInt32? {
    sample?.bumper ?? bench.flatMap { $0.moves ? $0.bumper : nil }
  }

  private func benchReading(_ callout: TwinCallout, _ state: BenchState) -> TwinReading {
    switch callout.kind {
    case .lidar: return lidar
    case .dock, .wall, .proximity: return .notModelled
    case .cliff(let i):
      guard i < 4, state.moves else { return .notModelled }
      let drop = state.cliff >> i & 1 != 0
      return TwinReading(drop ? L.sensorValueDrop : L.sensorValueFloor, drop ? .alert : .normal)
    case .bumper:
      guard state.moves else { return .notModelled }
      let open = L.sensorValueOpen, closed = L.sensorValueClosed
      let left = state.bumper & 1 == 0 ? open : closed
      let right = state.bumper & 2 == 0 ? open : closed
      return TwinReading(L.sensorValueSwitches(left: left, right: right), state.bumper != 0 ? .alert : .normal)
    case .wheel(let i):
      guard state.moves else { return .notModelled }
      let speed = state.wheels[i]
      let direction: UInt32 = speed > 0 ? 1 : speed < 0 ? 2 : 0
      return wheel(direction, speed, state.duty[i], state.pulses[i])
    case .imu:
      guard state.moves else { return .notModelled }
      let gyro = state.gyro, accel = state.accel
      let g = Self.axes(gyro), a = Self.axes(accel)
      return TwinReading(
        "\(Self.axesLine("ω", gyro))\n\(Self.axesLine("a", accel))",
        detail: L.sensorValueGyro(gyro: g, accel: a) + ", " + L.sensorValueEdges(n: Int(clamping: state.edges)))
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
      guard sig.ir != 2 else { return TwinReading(L.sensorValueNoStation, .noSignal) }
      let labels = sig.masks.map { String($0, radix: 16, uppercase: true) }
      let text = L.sensorValueReceivers(left: labels[0], top: labels[1], right: labels[2])
      let sectors = [
        L.sensorValueInnerLeft, L.sensorValueInnerRight,
        L.sensorValueOuterLeft, L.sensorValueOuterRight,
      ]
      let beams = sig.sectors.map { visible in
        let names = sectors.indices.compactMap { i in visible[i] != 0 ? sectors[i] : nil }
        return names.isEmpty ? L.sensorValueDark : names.joined(separator: ", ")
      }
      func state(_ code: UInt32) -> String {
        switch code {
        case 1: return L.sensorValueNo
        case 2: return L.sensorValueYes
        default: return L.sensorValueUnknown
        }
      }
      let ir = L.sensorValueVisibleIr(left: beams[0], top: beams[1], right: beams[2])
      let source = L.sensorValuePadContact(state: state(sig.seated)) + " " + L.sensorValuePilot(state: state(sig.pilot))
      let battery = L.sensorValueRatedVoltage(state: state(sig.rated)) + " " + L.sensorValueCharging(state: state(sig.charging))
      return TwinReading(text, detail: [ir, source, battery].joined(separator: " "))
    case .cliff(let i):
      guard i < 4 else { return .notModelled }
      let code = [row.cliffFL, row.cliffFR, row.cliffSL, row.cliffSR][i]
      let reading = sig.cliff[i]
      guard reading != 0 else { return .notModelled }
      guard reading != 1 else { return .none }
      let drop = reading == 3
      let state = drop ? L.sensorValueDrop : L.sensorValueFloor
      let level = sig.cliffADC != 0 ? L.sensorValueAdc(code: "\(code)") : L.sensorValueBit(bit: drop ? "1" : "0")
      return TwinReading("\(state) · \(level)", drop ? .alert : .normal)
    case .wall:
      guard sig.wall != 0 else { return .notModelled }
      guard sig.wall == 2 else { return .none }
      let code = "\(row.wall)"
      // A library is given the code itself, with no pin to select.
      let detail = sig.sil != 0 ? L.sensorValueAdc(code: code)
        : sig.wallSelected != 0 ? L.sensorValuePa0Selected(code: code) : L.sensorValuePa0NotSelected(code: code)
      return TwinReading(L.sensorValueAdc(code: code), detail: detail)
    case .bumper:
      let open = L.sensorValueOpen, closed = L.sensorValueClosed
      let left = sig.bumperL == 0 ? open : closed
      let right = sig.bumperR == 0 ? open : closed
      let travel = Units.millimetres(row.travelMM) + " mm"
      return TwinReading(
        "\(L.sensorValueSwitches(left: left, right: right))\n\(travel)", sig.bumperL != 0 || sig.bumperR != 0 ? .alert : .normal,
        detail: L.sensorValueShell(left: left, right: right, travel: travel))
    case .wheel(let i):
      return i == 0 ? wheel(sig.wheelL, row.rimL, row.dutyL, row.pulsesL)
        : wheel(sig.wheelR, row.rimR, row.dutyR, row.pulsesR)
    case .imu: return imu
    case .proximity: return .notModelled
    }
  }

  private func wheel(_ direction: UInt32, _ rim: Double, _ duty: Double, _ pulses: UInt64) -> TwinReading {
    let motion = direction == 1 ? L.sensorValueForward :
      direction == 2 ? L.sensorValueReverse : L.sensorValueStopped
    let speed = Units.millimetresPerSecond(rim, signed: true) + " mm/s"
    let command = Units.percent(duty) + " %"
    let count = L.sensorValuePulses(n: String(pulses))
    return TwinReading(
      "\(speed) \(command)\n\(count)",
      detail: L.sensorValueRim(speed: speed, motion: motion, count: count, duty: command))
  }

  private static func axes(_ vector: [Double]) -> String {
    vector.map { Units.fixed($0, 4) }.joined(separator: " ")
  }

  /// Three axes in a line of the narrowest column: one decimal from ten on, and
  /// no space after the symbol where all three are signed. At the minimum
  /// inspector width there are 18 monospace characters; the full values are in
  /// the help and for VoiceOver.
  private static func axesLine(_ symbol: String, _ vector: [Double]) -> String {
    let xyz = vector.map { Units.fixed($0, abs($0) < 10 ? 2 : 1) }.joined(separator: " ")
    return symbol + (xyz.count > 16 ? "" : " ") + xyz
  }

  private static func imuReading(_ sample: SignalInfo?) -> TwinReading {
    guard let s = sample, s.imu != 0 else { return .none }
    // A rate is shown where one is told.
    let rate = s.imuHz > 0 ? "\(s.imuHz) Hz" : nil
    let gyro = [s.gyroX, s.gyroY, s.gyroZ]
    let accel = [s.accelX, s.accelY, s.accelZ]
    let g = axes(gyro), a = axes(accel)
    let detail = [L.sensorValueGyro(gyro: g, accel: a), rate].compactMap { $0 }.joined(separator: ", ")
    let angular = axesLine("ω", gyro), linear = axesLine("a", accel)
    return TwinReading("\(angular)\n\(linear)", detail: detail, rate: rate)
  }

  private var benchTiles: [TelemetryTile] {
    let m = bench.flatMap { $0.moves ? $0 : nil }
    let scan = TelemetryTile(
      title: L.telemetryLidar,
      value: scanner == nil ? nil : L.telemetryRays(n: Int(clamping: rays)),
      note: scanner == nil ? L.telemetryNoScene : lidar.text,
      unavailable: L.sensorValueNotModelled)
    let yaw = pose.map { L.telemetryYaw(deg: Units.degrees($0.yaw)) } ?? L.telemetryPoseNote
    return [
      TelemetryTile(
        title: L.telemetryPosition,
        value: pose.map { "\(Units.metres($0.x)) · \(Units.metres($0.y)) m" }, note: yaw),
      TelemetryTile(
        title: L.telemetryVelocity,
        value: m.map { "\(Units.millimetresPerSecond(($0.wheels[0] + $0.wheels[1]) / 2)) · \(Units.radiansPerSecond($0.gyro[2]))" },
        note: "mm/s · rad/s"),
      TelemetryTile(
        title: L.telemetryWheelPwm,
        value: m.map { "\(Units.percent($0.duty[0])) / \(Units.percent($0.duty[1]))" },
        note: L.telemetryLeftRight),
      TelemetryTile(
        title: L.telemetryEncoders, value: m.map { "\($0.pulses[0]) / \($0.pulses[1])" },
        note: L.telemetryPulses),
      TelemetryTile(
        title: imuBus.map { L.telemetryImu(bus: $0) } ?? L.sensorImu, value: m.map { Units.radiansPerSecond($0.gyro[2]) },
        note: "Z rad/s · DRDY \(bench?.edges ?? 0)"),
    ] + (hasLidar ? [scan] : [])
  }

  var tiles: [TelemetryTile] {
    if bench != nil { return benchTiles }
    let position = pose.map { "\(Units.metres($0.x)) · \(Units.metres($0.y)) m" }
    let yaw = pose.map { L.telemetryYaw(deg: Units.degrees($0.yaw)) } ?? L.telemetryPoseNote
    let velocity = sample.map { "\(Units.millimetresPerSecond($0.forward)) · \(Units.radiansPerSecond($0.yawRate))" }
    let duty = sample.map { "\(Units.percent($0.dutyL)) / \(Units.percent($0.dutyR))" }
    let pulses = sample.map { s in
      let pair = "\(s.pulsesL)/\(s.pulsesR)"
      // Seven digits on both sides still fit one line in the narrowest tile.
      return (14...15).contains(pair.count) ? pair : "\(s.pulsesL) / \(s.pulsesR)"
    }
    let z = signals.flatMap { $0.imu != 0 ? Units.radiansPerSecond($0.gyroZ) : nil }
    let imuNote = benchEdges.map { "Z rad/s · DRDY \($0)" }
      ?? imu.rate.map { signals?.sil == 1 ? "Z rad/s · \($0)" : "Z rad/s · DRDY \($0)" }
      ?? (imuBus == nil ? "Z rad/s" : "Z rad/s · DRDY")
    let trace = drdy > 0 ? "\n" + L.sensorValueEdges(n: drdy) : ""
    let lidarValue = (rays > 0 || scanner != nil) ? L.telemetryRays(n: Int(clamping: rays)) : nil
    let scan = TelemetryTile(title: L.telemetryLidar, value: lidarValue,
      note: scanner == nil ? L.telemetryRpmState : lidar.text,
      unavailable: lidar.state == .notModelled ? L.sensorValueNotModelled : L.sensorValueNoSignal)
    return [
      TelemetryTile(title: L.telemetryPosition, value: position, note: yaw),
      TelemetryTile(
        title: L.telemetryVelocity, value: velocity, note: "mm/s · rad/s",
        help: L.telemetryPhysicsTruth),
      TelemetryTile(title: L.telemetryWheelPwm, value: duty, note: L.telemetryLeftRight),
      TelemetryTile(title: L.telemetryEncoders, value: pulses, note: L.telemetryPulses),
      TelemetryTile(title: imuBus.map { L.telemetryImu(bus: $0) } ?? L.sensorImu, value: z, note: imuNote, help: imu.detail + trace),
    ] + (hasLidar ? [scan] : [])
  }
}
