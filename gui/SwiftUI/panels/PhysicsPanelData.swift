// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The lanes of the Physics screen: gui/shared/data/physics.json, which the
/// other apps read too.
struct PhysicsLayout: Decodable {
  let spansMS: [UInt64]
  let defaultSpanMS: UInt64
  let lanes: [PhysicsLane]

  private enum CodingKeys: String, CodingKey {
    case spansMS = "spans_ms"
    case defaultSpanMS = "default_span_ms"
    case lanes
  }

  static let shared: PhysicsLayout = {
    do { return try JSONDecoder().decode(PhysicsLayout.self, from: Data(SharedData.physics.utf8)) }
    catch { preconditionFailure("data/physics.json: \(error)") }
  }()
}

struct PhysicsLane: Decodable {
  let title: String?
  let unit: String
  let digital: Bool?
  let lines: [PhysicsLine]
}

struct PhysicsLine: Decodable {
  let value: PhysicsValue
  let name: String?
  let scale: Double?
  /// A direction: the value is the angle within half a turn either way, in
  /// degrees, and no line joins it across the back.
  let direction: Bool?
  /// The flag of a part without which there is nothing to read.
  let requires: UInt32?

  func read(_ sample: PhysicsV1) -> Double? {
    if let requires, sample.flags & requires == 0 { return nil }
    let raw: Double =
      switch value {
      case .roll: sample.roll
      case .pitch: sample.pitch
      case .accelX: sample.accelX
      case .accelY: sample.accelY
      case .accelZ: sample.accelZ
      case .yawRate: sample.yawRate
      case .suspensionL: sample.suspensionL
      case .suspensionR: sample.suspensionR
      case .speedL: sample.speedL
      case .speedR: sample.speedR
      case .rimL: sample.rimL
      case .rimR: sample.rimR
      case .loadL: sample.loadL
      case .loadR: sample.loadR
      case .slipL: sample.slipL ? 1 : 0
      case .slipR: sample.slipR ? 1 : 0
      case .swivel: sample.swivel
      case .bumper: sample.bumper
      }
    let value = raw * (scale ?? 1)
    return direction == true ? value - 360 * ((value - 180) / 360).rounded(.up) : value
  }

  /// Whether a line goes from `a` to `b`, the values of two steps in turn.
  func joins(_ a: Double, _ b: Double) -> Bool {
    direction != true || abs(b - a) <= 180
  }
}

enum PhysicsValue: String, Decodable {
  case roll, pitch, swivel, bumper
  case accelX = "accel_x", accelY = "accel_y", accelZ = "accel_z", yawRate = "yaw_rate"
  case suspensionL = "suspension_l", suspensionR = "suspension_r"
  case speedL = "speed_l", speedR = "speed_r", rimL = "rim_l", rimR = "rim_r"
  case loadL = "load_l", loadR = "load_r", slipL = "slip_l", slipR = "slip_r"
}

/// A lane's title or a line's name, from the string table.
func physicsWord(_ key: String) -> String {
  switch key {
  case "accel": L.physicsQuantityAccel
  case "yaw_rate": L.physicsQuantityYawRate
  case "suspension": L.physicsQuantitySuspension
  case "wheel": L.physicsQuantityWheel
  case "rim": L.physicsQuantityRim
  case "load": L.physicsQuantityLoad
  case "slip": L.physicsQuantitySlip
  case "castor": L.physicsQuantityCastor
  case "bumper": L.physicsQuantityBumper
  case "roll": L.physicsLineRoll
  case "pitch": L.physicsLinePitch
  case "x": L.physicsLineX
  case "y": L.physicsLineY
  case "z": L.physicsLineZ
  case "left": L.physicsLineLeft
  case "right": L.physicsLineRight
  default: preconditionFailure("data/physics.json names no string: \(key)")
  }
}

/// A lane as drawn: the runs of points of each line, the time from 0 to 1 over
/// the window, and the scale the lines share. Nothing joins two runs: between
/// them samples were lost, or the world began anew.
struct PhysicsPlot {
  var lines: [[[SIMD2<Double>]]]
  var scale: Double
}

/// A step holds until the next 2.5 ms boundary, even in a 1 ms window.
/// Never borrow a future sample, extend through a gap or join two epochs.
struct PhysicsWindow {
  let start, end, span: UInt64

  init(end: UInt64, span: UInt64) {
    self.end = end
    self.span = span
    start = end > span ? end - span : 0
  }

  var firstTick: UInt64 {
    start >= PhysicsV1.stepTicks ? start - PhysicsV1.stepTicks + 1 : 0
  }

  func current(_ samples: [PhysicsV1]) -> PhysicsV1? {
    guard let last = samples.last, last.ticks <= end, end - last.ticks < PhysicsV1.stepTicks
    else { return nil }
    return last
  }

  static func adjacent(_ a: PhysicsV1, _ b: PhysicsV1) -> Bool {
    a.run == b.run && a.epoch == b.epoch && b.sequence == a.sequence + 1
      && b.ticks == a.ticks + PhysicsV1.stepTicks
  }

  /// The lowest and the highest value of every `column` ticks, in the order
  /// they came: a peak shorter than a pixel stays. The columns are fixed in the
  /// run's time and not in the window, so a peak keeps its height while the
  /// plot moves.
  static func envelope(_ samples: [(UInt64, Double)], column: UInt64) -> [(UInt64, Double)] {
    let column = max(column, 1)
    var kept = [(UInt64, Double)]()
    var i = 0
    while i < samples.count {
      let at = samples[i].0 / column
      var low = samples[i], high = samples[i]
      i += 1
      while i < samples.count && samples[i].0 / column == at {
        if samples[i].1 < low.1 { low = samples[i] }
        if samples[i].1 > high.1 { high = samples[i] }
        i += 1
      }
      kept.append(low.0 <= high.0 ? low : high)
      if low.0 != high.0 { kept.append(low.0 <= high.0 ? high : low) }
    }
    return kept
  }

  /// The next round number, so that a plot does not change its scale with every
  /// peak that comes or goes.
  static func roundScale(_ peak: Double) -> Double {
    let peak = max(peak, 0.01)
    let decade = pow(10, floor(log10(peak)))
    let steps = [1, 1.5, 2, 3, 4, 5, 6, 8, 10]
    return (steps.first { $0 * decade >= peak * (1 - 1e-9) } ?? 10) * decade
  }

  /// `lane` over `samples`, those that reach into the window, for a plot of
  /// `columns` pixels.
  func plot(_ lane: PhysicsLane, _ samples: [PhysicsV1], columns: Int) -> PhysicsPlot {
    let column = span / UInt64(max(columns, 1))
    // Fewer than one step in a pixel: each holds until the next is due.
    let hold = column <= PhysicsV1.stepTicks
    func point(_ tick: UInt64, _ value: Double) -> SIMD2<Double> {
      SIMD2(Double(max(tick, start) - start) / Double(max(span, 1)), value)
    }
    func held(_ sample: (UInt64, Double)) -> [SIMD2<Double>] {
      [point(sample.0, sample.1), point(min(end, sample.0 + PhysicsV1.stepTicks), sample.1)]
    }
    let lines = lane.lines.map { line in
      var runs = [[(UInt64, Double)]]()
      var last: PhysicsV1?
      for sample in samples {
        guard let value = line.read(sample) else {
          last = nil
          continue
        }
        if let last, Self.adjacent(last, sample), line.joins(runs[runs.count - 1].last!.1, value) {
          runs[runs.count - 1].append((sample.ticks, value))
        } else {
          runs.append([(sample.ticks, value)])
        }
        last = sample
      }
      return runs.map { run -> [SIMD2<Double>] in
        if hold { return run.flatMap(held) }
        let kept = Self.envelope(run, column: column)
        return kept.count == 1 ? held(kept[0]) : kept.map { point($0.0, $0.1) }
      }
    }
    let peak = lines.joined().joined().reduce(0) { max($0, abs($1.y)) }
    return PhysicsPlot(lines: lines, scale: lane.digital == true ? 1 : Self.roundScale(peak))
  }

  /// A value at the cursor, or what stands for it where there is none.
  static func reading(_ value: Double?, digital: Bool) -> String {
    guard let value else { return L.sensorValueNoSignal }
    if digital { return value == 0 ? L.physicsNo : L.physicsYes }
    let text = Units.fixed(value, 3)
    return text.count <= 8 ? text : Units.fixed(value, 0)
  }
}
