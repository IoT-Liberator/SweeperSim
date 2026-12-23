// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The robot seen from above, drawn from the description of the robot: body, wheels, bumper arc, LiDAR turret, IMU, cliff and
/// wall-follow sensors, dock IR receivers, and one callout per sensor with its
/// guide line and current value. Missing models and silent channels have
/// separate muted readings.

private enum L {
  static let title = String(localized: "Robot · live")
  static let source = String(localized: "Sensors and geometry from SDF")
  static let front = String(localized: "FRONT")
  static let top = String(localized: "top")
  static let underneath = String(localized: "underneath")
  static let description = String(
    localized: "The robot seen from above, with its sensors and their current state")
  static let contact = String(localized: "contact")
  static let missing = String(localized: "The robot description could not be read.")
}

struct RobotTwinSection: View {
  let robot: Result<RobotGeometry, Error>
  let readings: RobotReadings

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: L.title) { Text(L.source) }
      switch robot {
      case .success(let description):
        RobotTwin(robot: description, reading: readings.reading, bumperContact: readings.bumperContact)
      case .failure(let error):
        VStack(alignment: .leading, spacing: 4) {
          Label(L.missing, systemImage: "exclamationmark.triangle")
          Text(error.localizedDescription).font(.caption).foregroundStyle(.secondary)
        }
      }
    }
  }
}

struct RobotTwin: View {
  let robot: RobotGeometry
  let reading: (TwinCallout) -> TwinReading
  /// Closed switches, bit 0 left and bit 1 right. Nil until the first sample.
  let bumperContact: UInt32?

  private let rowHeight = 42.0
  private let callouts: [TwinCallout]

  init(robot: RobotGeometry, reading: @escaping (TwinCallout) -> TwinReading, bumperContact: UInt32?) {
    self.robot = robot
    self.reading = reading
    self.bumperContact = bumperContact
    callouts = robot.callouts()
  }

  /// Placement of everything, computed once per size.
  private struct Layout {
    let size: CGSize
    let labelWidth: Double
    let centre: CGPoint
    let scale: Double  // points per metre
    func point(_ x: Double, _ y: Double) -> CGPoint {
      // Front is up and the left of the robot is the left of the picture.
      CGPoint(x: centre.x - y * scale, y: centre.y - x * scale)
    }
  }

  private func layout(_ size: CGSize) -> Layout {
    let labelWidth = min(150, max(96, size.width * 0.31))
    let free = size.width - 2 * (labelWidth + 10)
    let radius = min(free / 2, (size.height - 44) / 2)
    return Layout(
      size: size, labelWidth: labelWidth,
      centre: CGPoint(x: size.width / 2, y: 20 + (size.height - 20) / 2 - 10),
      scale: max(40, radius) / robot.radius)
  }

  /// The y of row `index` of `count` on one side.
  private func rowY(_ index: Int, of count: Int, in height: Double) -> Double {
    let step = (height - 6) / Double(max(count, 1))
    return 3 + step * (Double(index) + 0.5)
  }

  var height: Double {
    let left = callouts.filter { $0.side == .left }.count
    return rowHeight * Double(max(left, callouts.count - left)) + 28
  }

  var body: some View {
    VStack(spacing: 6) {
      GeometryReader { proxy in
        let lay = layout(proxy.size)
        ZStack {
          Canvas { g, _ in draw(&g, lay) }
          ForEach(Array(callouts.enumerated()), id: \.element.id) { _, callout in
            label(callout, lay)
          }
        }
      }
      .frame(height: height)
      legend
    }
    .accessibilityElement(children: .contain)
    .accessibilityLabel(Text(L.description))
  }

  private var legend: some View {
    HStack(spacing: 16) {
      Spacer()
      HStack(spacing: 5) {
        Rectangle().fill(.secondary).frame(width: 18, height: 1.5)
        Text(L.top)
      }
      HStack(spacing: 5) {
        Line().stroke(.secondary, style: StrokeStyle(lineWidth: 1.5, dash: [2, 3]))
          .frame(width: 18, height: 2)
        Text(L.underneath)
      }
      Spacer()
    }
    .font(.caption).foregroundStyle(.secondary)
    .accessibilityHidden(true)
  }

  private struct Line: Shape {
    func path(in rect: CGRect) -> Path {
      var p = Path()
      p.move(to: CGPoint(x: rect.minX, y: rect.midY))
      p.addLine(to: CGPoint(x: rect.maxX, y: rect.midY))
      return p
    }
  }

  // MARK: Labels

  private func anchor(_ callout: TwinCallout, _ lay: Layout) -> CGPoint {
    let side = callouts.filter { $0.side == callout.side }
    let index = side.firstIndex { $0.id == callout.id } ?? 0
    let y = rowY(index, of: side.count, in: lay.size.height)
    return callout.side == .left ? CGPoint(x: lay.labelWidth, y: y) : CGPoint(x: lay.size.width - lay.labelWidth, y: y)
  }

  @ViewBuilder private func label(_ callout: TwinCallout, _ lay: Layout) -> some View {
    let at = anchor(callout, lay)
    let value = reading(callout)
    let lines = value.text.components(separatedBy: "\n")
    let left = callout.side == .left
    VStack(alignment: left ? .trailing : .leading, spacing: 1) {
      Text(callout.name + (value.rate.map { " \($0)" } ?? ""))
        .font(.system(size: 11, weight: .semibold)).lineLimit(1).minimumScaleFactor(0.76)
      ForEach(lines.indices, id: \.self) { i in
        Text(lines[i])
          .font(.system(size: 11, weight: value.state == .alert ? .bold : .regular, design: .monospaced))
          .foregroundStyle(color(value.state)).lineLimit(1).minimumScaleFactor(0.70)
      }
    }
    .frame(width: lay.labelWidth - 8, alignment: left ? .trailing : .leading)
    .position(x: left ? at.x - (lay.labelWidth - 8) / 2 - 2 : at.x + (lay.labelWidth - 8) / 2 + 2, y: at.y)
    .help("\(callout.name) · \(callout.detail)\n\(value.detail)")
    .accessibilityElement(children: .ignore)
    .accessibilityLabel(Text(callout.name))
    .accessibilityValue(Text(value.detail))
    .accessibilityAddTraits(.updatesFrequently)
  }

  private func color(_ state: TwinReading.State) -> Color {
    switch state {
    case .normal: return .accentColor
    case .alert: return Theme.danger
    case .noSignal, .notModelled: return .secondary
    }
  }

  // MARK: Drawing

  /// A short dotted ray of a wall or proximity sensor.
  private func ray(_ sensor: RobotGeometry.Ranger, _ lay: Layout) -> (CGPoint, CGPoint) {
    (lay.point(sensor.position[0], sensor.position[1]),
     lay.point(sensor.position[0] + 0.05 * cos(sensor.yaw), sensor.position[1] + 0.05 * sin(sensor.yaw)))
  }

  /// One guide: from its label, a short lead and on to the part.
  private func guide(_ callout: TwinCallout, _ lay: Layout) -> [CGPoint] {
    let from = anchor(callout, lay)
    let dir = callout.side == .left ? 1.0 : -1.0
    return [CGPoint(x: from.x + dir * 2, y: from.y), CGPoint(x: from.x + dir * 12, y: from.y),
            lay.point(callout.target.x, callout.target.y)]
  }

  /// Every line drawn around FRONT, and the box the word takes, in a drawing of this size.
  func front(in size: CGSize) -> (word: CGRect, lines: [(CGPoint, CGPoint)]) {
    let lay = layout(size)
    var lines = robot.rangers.filter { $0.kind != .floor }.map { ray($0, lay) }
    for callout in callouts {
      let points = guide(callout, lay)
      lines += [(points[0], points[1]), (points[1], points[2])]
    }
    let ahead = robot.rangers.filter { $0.kind != .floor }.map { $0.position[0] + 0.05 * cos($0.yaw) }
    let y = lay.centre.y - ahead.reduce(robot.radius, max) * lay.scale - 10
    var word = CGRect(x: lay.centre.x - 20, y: y - 6, width: 40, height: 12)
    while word.minY > 0 && lines.contains(where: { Self.crosses($0.0, $0.1, word) }) { word.origin.y -= 2 }
    word.origin.y = max(word.minY, 0)
    return (word, lines)
  }

  /// Whether the line from `a` to `b` enters the box.
  private static func crosses(_ a: CGPoint, _ b: CGPoint, _ box: CGRect) -> Bool {
    var from = 0.0, to = 1.0
    let dx = b.x - a.x, dy = b.y - a.y
    for (p, q) in [(-dx, a.x - box.minX), (dx, box.maxX - a.x), (-dy, a.y - box.minY), (dy, box.maxY - a.y)] {
      if p == 0 {
        if q < 0 { return false }
      } else if p < 0 {
        from = max(from, q / p)
      } else {
        to = min(to, q / p)
      }
    }
    return from <= to
  }

  private func draw(_ g: inout GraphicsContext, _ lay: Layout) {
    let line = Color.primary.opacity(0.55)
    let faint = Color.secondary
    let r = robot.radius
    let c = lay.centre
    let s = lay.scale

    // Body.
    g.fill(Path(ellipseIn: CGRect(x: c.x - r * s, y: c.y - r * s, width: 2 * r * s, height: 2 * r * s)),
      with: .color(Theme.panel))
    g.stroke(Path(ellipseIn: CGRect(x: c.x - r * s, y: c.y - r * s, width: 2 * r * s, height: 2 * r * s)),
      with: .color(line), lineWidth: 1.5)
    let word = front(in: lay.size).word
    g.draw(Text(L.front).font(.system(size: 10, weight: .semibold)).foregroundStyle(.secondary),
      at: CGPoint(x: word.midX, y: word.midY))

    for w in robot.wheels {
      let centre = lay.point(w.position[0], w.position[1])
      let rect = CGRect(x: centre.x - w.width / 2 * s, y: centre.y - w.radius * s,
                        width: w.width * s, height: 2 * w.radius * s)
      g.fill(Path(roundedRect: rect, cornerRadius: 2), with: .color(line))
    }

    // Bumper: the front arc; the part in contact is thick, red and labelled.
    let half = robot.bumperCoverage / 2
    func arc(_ from: Double, _ to: Double) -> Path {
      var path = Path()
      let steps = 36
      for i in 0...steps {
        let a = from + (to - from) * Double(i) / Double(steps)
        let q = lay.point((r - 0.006) * cos(a), (r - 0.006) * sin(a))
        if i == 0 { path.move(to: q) } else { path.addLine(to: q) }
      }
      return path
    }
    g.stroke(arc(-half, half), with: .color(faint), style: StrokeStyle(lineWidth: 3, lineCap: .round))
    if let mask = bumperContact, mask != 0 {
      let left = mask & 1 != 0, right = mask & 2 != 0
      g.stroke(arc(right ? -half : 0, left ? half : 0), with: .color(Theme.danger),
        style: StrokeStyle(lineWidth: 6, lineCap: .round))
      g.draw(Text(L.contact).font(.system(size: 10, weight: .bold)).foregroundStyle(Theme.danger),
        at: lay.point(r + 0.03, left ? 0.09 : -0.09))
    }

    // LiDAR turret with its dotted ring.
    if let lidar = robot.lidar, let turretRadius = lidar.turretRadius {
      let turret = lay.point(lidar.position[0], lidar.position[1])
      let tr = turretRadius * s
      g.fill(Path(ellipseIn: CGRect(x: turret.x - tr, y: turret.y - tr, width: 2 * tr, height: 2 * tr)),
        with: .color(Theme.window))
      g.stroke(Path(ellipseIn: CGRect(x: turret.x - tr, y: turret.y - tr, width: 2 * tr, height: 2 * tr)),
        with: .color(line), lineWidth: 1.5)
      let ring = tr * 1.3
      g.stroke(Path(ellipseIn: CGRect(x: turret.x - ring, y: turret.y - ring, width: 2 * ring, height: 2 * ring)),
        with: .color(faint), style: StrokeStyle(lineWidth: 1, dash: [2, 3]))
    }

    // IMU, inside.
    if let at = robot.imu {
      let imu = lay.point(at[0], at[1])
      g.fill(Path(CGRect(x: imu.x - 4, y: imu.y - 4, width: 8, height: 8)), with: .color(line))
    }

    for sensor in robot.rangers {
      let q = lay.point(sensor.position[0], sensor.position[1])
      if sensor.kind == .floor {
        // Under the robot, so a dotted ring.
        g.stroke(Path(ellipseIn: CGRect(x: q.x - 6, y: q.y - 6, width: 12, height: 12)),
          with: .color(faint), style: StrokeStyle(lineWidth: 1, dash: [2, 2]))
        g.fill(Path(ellipseIn: CGRect(x: q.x - 2, y: q.y - 2, width: 4, height: 4)), with: .color(faint))
      } else {
        // A short dotted radius at its yaw.
        let (from, tip) = ray(sensor, lay)
        var line = Path()
        line.move(to: from)
        line.addLine(to: tip)
        g.stroke(line, with: .color(faint), style: StrokeStyle(lineWidth: 1.5, dash: [2, 2]))
      }
    }

    // Dock IR receivers: small squares on the edge.
    for receiver in robot.dockReceivers {
      let q = lay.point(receiver[0], receiver[1])
      g.fill(Path(CGRect(x: q.x - 3, y: q.y - 3, width: 6, height: 6)), with: .color(line))
    }

    // Guide lines and their end dots.
    for callout in callouts {
      let points = guide(callout, lay)
      let end = points[2]
      var path = Path()
      path.addLines(points)
      g.stroke(path, with: .color(faint), lineWidth: 1)
      g.fill(Path(ellipseIn: CGRect(x: end.x - 2.5, y: end.y - 2.5, width: 5, height: 5)), with: .color(line))
    }
  }
}
