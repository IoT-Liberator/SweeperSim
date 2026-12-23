// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The driver sends setpoints. Only the MCU's decoded, CRC-checked reply
/// supplies the right hand column, even before the first valid TLV 7.
struct MotionPanel: View {
  @ObservedObject var s: Session
  private var m: MotionState? { s.snapshot?.motion }
  private var report: MotionReport? { s.recording.reports.last }
  private let t = palette
  private func number(_ x: Double?, _ digits: Int = 3) -> String {
    guard let x else { return "—" }
    return String(format: "%.*f", digits, x == 0 ? 0 : x)
  }
  private func value(_ i: Int) -> String { number(report?.values[i]) }
  var body: some View {
    VStack(spacing: 0) {
      HStack(spacing: 8) {
        Image(systemName: "arrow.triangle.swap").foregroundStyle(blue)
        Text("Motion").fontWeight(.semibold)
        Text("·  \(s.status)").foregroundStyle(t.sub)
        Text(clockText(s.ticks)).monospacedDigit().foregroundStyle(t.sub)
        Spacer()
        Button {
          s.save(reportsOnly: true)
        } label: {
          Label("Export TLV 7", systemImage: "square.and.arrow.up")
        }
        .disabled(report == nil).controlSize(.small)
      }.padding(.horizontal, 15).frame(height: 43)
      Divider()
      DriveControls(s: s)
      Divider()
      if let issue = s.issue {
        HStack {
          Text(issue).lineLimit(2).foregroundStyle(orange)
          Spacer()
          Button("Reset") { s.reset() }
        }.padding(9)
      }
      HStack(spacing: 0) {
        ZStack {
          PlaneView(pose: m?.pose ?? [0, 0, 0], rec: s.recording)
          VStack(alignment: .leading, spacing: 4) {
            HStack {
              Label("Physics model", systemImage: "location.north.circle.fill").foregroundStyle(blue)
                .fontWeight(.semibold)
              Spacer()
              Text("Flat ground").foregroundStyle(t.sub)
            }
            Spacer()
            Text("X  " + number(m?.pose[0]) + " m     Y  " + number(m?.pose[1]) + " m")
            Text("Heading  " + number(m.map { $0.pose[2] * 180 / .pi }, 1) + "°")
          }.monospacedDigit().font(.system(size: 12)).padding(12)
        }.background(adaptive(0xf3f7fc, 0x1c242e))
        Divider()
        GeometryReader { proxy in
          ScrollView {
            VStack(alignment: .leading, spacing: 0) {
              HStack {
                Text("Motors · TIM3").fontWeight(.semibold)
                Spacer()
                Text("Left / Right").foregroundStyle(t.sub)
              }.frame(height: 27)
              data(
                "PWM",
                m.map { number($0.duty[0] * 100, 1) + " / " + number($0.duty[1] * 100, 1) + " %" }
                  ?? "—")
              data(
                "Wheels",
                m.map {
                  number($0.wheels[0] * 1000, 1) + " / " + number($0.wheels[1] * 1000, 1) + " mm/s"
                } ?? "—")
              data("Pulses", m.map { "\($0.pulses[0]) / \($0.pulses[1])" } ?? "—")
              Divider().padding(.vertical, 6)
              HStack {
                Text("UART2 · TLV 7").fontWeight(.semibold)
                Spacer()
                Text(report == nil ? "Waiting for report" : "\(m?.received ?? 0) · CRC OK")
                  .foregroundStyle(report == nil ? t.sub : turquoise)
              }.frame(height: 27)
              data("Tick MCU", report.map { "\($0.ms) ms" } ?? "—")
              data("Counters", report.map { "\($0.wheels[0]) / \($0.wheels[1])" } ?? "—", blue)
              data("Accel. m/s²", vec(0))
              data("Gyro rad/s", vec(3), turquoise)
              data("Q · X / Y", value(6) + "   " + value(7))
              data("Q · Z / W", value(8) + "   " + value(9))
              data("Filtered average", value(10))
              if let r = report {
                data("Received", ms(r.tick) + " ms")
                data(
                  "Since last TLV",
                  number(Double(s.ticks - r.tick) / Double(ticksPerMS), 1) + " ms")
              }
            }.padding(.horizontal, 12).padding(.vertical, 6)
          }.font(.system(size: 12))
        }.frame(width: 328)
      }
      Divider()
      HStack {
        Text(
          m.map {
            "C0 request    " + number($0.command[0] * 1000, 0) + " mm/s    "
              + number($0.command[1], 2) + " rad/s"
          } ?? "Commands via UART2")
        Spacer()
        Text(report == nil ? "Initializing on run" : "Simulated IMU and encoders")
      }.font(.system(size: 11)).monospacedDigit().foregroundStyle(t.sub).frame(height: 27).padding(
        .horizontal, 12)
    }
  }
  func vec(_ i: Int) -> String { (i..<(i + 3)).map { value($0) }.joined(separator: "  ") }
  func data(_ name: String, _ text: String, _ color: Color = palette.text) -> some View {
    HStack(spacing: 3) {
      Text(name).foregroundStyle(t.sub)
      Spacer(minLength: 2)
      Text(text).monospaced().foregroundStyle(color).lineLimit(1).minimumScaleFactor(0.8)
    }.frame(height: 22)
  }
}

private struct PlaneView: View {
  let pose: [Double]
  let rec: Recording
  var body: some View {
    Canvas { g, size in
      let x = pose[0]
      let y = pose[1]
      let heading = pose[2]
      // Follow the chassis. The floor grid and start marker are world fixed.
      let k = min(size.width / 1.75, max(1, size.height - 65) / 1.20)
      let mid = CGPoint(x: size.width / 2, y: size.height / 2 - 5)
      let dx = mid.x - x * k
      let dy = mid.y + y * k
      let pitch = k * 0.25
      let grid = adaptive(0xb4c7df, 0x4a5d75, 0.45)
      for xx in stride(
        from: dx.truncatingRemainder(dividingBy: pitch), through: size.width, by: pitch)
      {
        g.seg([p(xx, 0), p(xx, size.height)], grid, 0.7)
      }
      for yy in stride(
        from: dy.truncatingRemainder(dividingBy: pitch), through: size.height, by: pitch)
      {
        g.seg([p(0, yy), p(size.width, yy)], grid, 0.7)
      }
      var trace = Path()
      trace.move(to: p(dx, dy))
      for point in rec.path { trace.addLine(to: p(dx + point.x * k, dy - point.y * k)) }
      trace.addLine(to: mid)
      g.stroke(
        trace, with: .color(blue.opacity(0.65)), style: StrokeStyle(lineWidth: 3, lineJoin: .round))
      g.oval(dx, dy, 5, 5, blue)
      let r = 0.1765 * k
      var b = g
      b.translateBy(x: mid.x, y: mid.y)
      b.rotate(by: .radians(-heading))
      b.oval(1, 3, r + 1, r + 1, ink(0x45698e, 0.16))
      b.oval(0, 0, r, r, adaptive(0xffffff, 0x2b3644))
      b.edge(0, 0, r, r, adaptive(0x6985a2, 0x93adc9), 1.6)
      for sign in [-1.0, 1.0] {
        b.rect(-0.032 * k, sign * 0.1195 * k - 0.01 * k, 0.064 * k, 0.02 * k, adaptive(0x354665, 0xbccbde), 2)
      }
      b.oval(-r * 0.18, 0, r * 0.26, r * 0.26, adaptive(0xdce9f7, 0x3c4b60))
      b.edge(-r * 0.18, 0, r * 0.25, r * 0.25, adaptive(0x7490b0, 0xa3bbd6), 1.4)
      b.seg([p(r * 0.29, 0), p(r * 1.48, 0)], blue, 2.4)
      b.seg([p(r * 1.2, -r * 0.18), p(r * 1.48, 0), p(r * 1.2, r * 0.18)], blue, 2.4)
      let a = size.width - 14
      g.seg([p(a - pitch, size.height - 18), p(a, size.height - 18)], palette.sub, 1.4)
      g.label("25 cm", a, size.height - 29, 10, palette.sub, .medium, .trailing)
    }.clipped()
  }
}

struct DriveControls: View {
  @ObservedObject var s: Session
  private func number(_ x: Double, _ digits: Int) -> String { String(format: "%.*f", digits, x) }
  private func preset(_ title: String, _ symbol: String, _ mm: Double, _ omega: Double) -> some View
  {
    let active =
      s.snapshot?.motion.map {
        abs($0.command[0] * 1000 - mm) < 0.001 && abs($0.command[1] - omega) < 0.001
      }
      ?? false
    let color = mm == 0 && omega == 0 ? orange : blue
    return Button {
      s.drive(mm / 1000, omega)
    } label: {
      HStack(spacing: 4) {
        Image(systemName: symbol).font(.system(size: 12, weight: .semibold))
        Text(title).lineLimit(1).font(.system(size: 12, weight: .medium))
      }.frame(maxWidth: .infinity).frame(height: 30)
        .foregroundStyle(active ? .white : color)
        .background(active ? color : color.opacity(0.09), in: RoundedRectangle(cornerRadius: 7))
        .contentShape(Rectangle())
    }.buttonStyle(.plain)
      .help("\(Int(mm)) mm/s · \(number(omega,2)) rad/s")
  }
  var body: some View {
    VStack(spacing: 7) {
      HStack(spacing: 6) {
        preset("Forward", "arrow.up", 180, 0)
        preset("Backward", "arrow.down", -130, 0)
        preset("Left", "arrow.counterclockwise", 0, 0.7)
        preset("Right", "arrow.clockwise", 0, -0.7)
        preset("Arc", "arrow.turn.up.right", 140, -0.55)
        preset("Stop", "stop.fill", 0, 0)
      }
      HStack(spacing: 8) {
        Text("\(Int(s.speedMM.rounded())) mm/s").frame(width: 82, alignment: .leading)
        Slider(value: $s.speedMM, in: -300...300, step: 10).accessibilityLabel(
          "Linear velocity in millimetres per second")
        Text(number(s.turnRate, 2) + " rad/s").frame(width: 90, alignment: .trailing)
        Slider(value: $s.turnRate, in: -1.5...1.5, step: 0.05).accessibilityLabel(
          "Angular velocity in radians per second")
        Button("Send") { s.drive(s.speedMM / 1000, s.turnRate) }.buttonStyle(
          .borderedProminent
        ).tint(
          blue)
      }.font(.system(size: 12)).monospacedDigit().controlSize(.small)
    }.padding(.horizontal, 12).padding(.vertical, 9).disabled(!s.canDrive)
  }
}
