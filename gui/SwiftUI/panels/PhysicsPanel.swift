// SPDX-License-Identifier: Apache-2.0
import SwiftUI

private extension PhysicsLane {
  var title: String {
    switch self {
    case .roll: L.physicsLaneRoll
    case .pitch: L.physicsLanePitch
    case .accelX: L.physicsLaneAcceleration(axis: "X")
    case .accelY: L.physicsLaneAcceleration(axis: "Y")
    case .accelZ: L.physicsLaneAcceleration(axis: "Z")
    case .yawRate: L.physicsLaneYawRate
    case .springL: L.physicsLaneSpring(side: "L")
    case .springR: L.physicsLaneSpring(side: "R")
    case .wheelL: L.physicsLaneWheelRpm(side: "L")
    case .wheelR: L.physicsLaneWheelRpm(side: "R")
    case .rimL: L.physicsLaneRim(side: "L")
    case .rimR: L.physicsLaneRim(side: "R")
    case .loadL: L.physicsLaneLoad(side: "L")
    case .loadR: L.physicsLaneLoad(side: "R")
    case .slipL: L.physicsLaneSlip(side: "L")
    case .slipR: L.physicsLaneSlip(side: "R")
    case .castor: L.physicsLaneCastor
    case .bumper: L.physicsLaneBumper
    }
  }

  var tint: Color {
    switch self {
    case .springL, .wheelL, .rimL, .loadL, .slipL: Channel.left.tint
    case .springR, .wheelR, .rimR, .loadR, .slipR: Channel.right.tint
    case .bumper: Theme.danger
    case .accelX, .accelY, .accelZ: Channel.drdy.tint
    default: Channel.console.tint
    }
  }

  func readout(_ sample: PhysicsV1) -> String {
    let v = value(sample)
    if digital { return v == 0 ? L.physicsNo : L.physicsYes }
    let text = Units.fixed(v, 3)
    return text.count <= 8 ? text : String(format: "%.4g", v)
  }
}

/// The physics graphs, a lane for each quantity, over the whole height they
/// are given. The span and the cursor are the caller's, and work while paused.
struct PhysicsPanel: View {
  @ObservedObject var history: PhysicsHistory
  @Binding var cursor: UInt64?
  let span: UInt64
  @FocusState private var focused: Bool

  private let nameWidth = 132.0
  /// A lane is no lower than this; below it the lanes scroll.
  private let minRowHeight = 15.0

  var body: some View {
    let latest = history.latest?.ticks
    let last = latest ?? 0
    let window = PhysicsWindow(end: min(cursor ?? last, last), span: span)
    let samples = history.samples(from: window.firstTick, through: window.end)
    VStack(spacing: 0) {
      if let oldest = history.oldest {
        VStack(spacing: 0) {
          if samples.isEmpty {
            VStack(spacing: 4) {
              losses
              Text(window.end < oldest.ticks ? L.physicsHistoryFrom(time: Units.analyzerMilliseconds(oldest.ticks)) : L.physicsEmptyWindow)
            }
            .foregroundStyle(.secondary)
            .frame(maxWidth: .infinity, maxHeight: .infinity)
            .background(Theme.wellBackground)
          } else {
            plots(samples, window: window)
          }
        }
        .focusable().focused($focused)
        .onKeyPress(.leftArrow) {
          cursor = window.end > PhysicsV1.stepTicks ? window.end - PhysicsV1.stepTicks : 0
          return .handled
        }
        .onKeyPress(.rightArrow) {
          cursor = min(window.end + PhysicsV1.stepTicks, last)
          return .handled
        }
        .onKeyPress(.return) { cursor = window.end; return .handled }
        .onKeyPress(.escape) { focused = false; return .handled }
        .accessibilityHint(Text(L.physicsKeys))
      } else {
        VStack(spacing: 4) {
          losses
          Text(L.physicsEmpty).foregroundStyle(.secondary)
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity)
        .background(Theme.wellBackground)
      }
      Divider()
      AnalyzerPlayback(
        cursor: $cursor, span: span, last: last,
        empty: latest == nil ? L.sensorValueNoSignal : nil)
    }
  }

  @ViewBuilder private var losses: some View {
    if history.dropped > 0 { loss(L.physicsSamplesLost(n: Int(clamping: history.dropped))) }
    if history.eventsLost > 0 { loss(L.inspectorEventsLost(n: Int(clamping: history.eventsLost))) }
  }

  private func loss(_ text: String) -> some View {
    Label(text, systemImage: "exclamationmark.triangle").foregroundStyle(Theme.danger)
  }

  private func plots(_ samples: [PhysicsV1], window: PhysicsWindow) -> some View {
    let current = window.current(samples)
    let scales = PhysicsWindow.scales(samples)
    let ruler = AnalyzerRuler(start: window.start, span: window.span)
    return VStack(alignment: .leading, spacing: 0) {
      HStack {
        Text(L.physicsLegend).foregroundStyle(.secondary)
        losses
      }
      .font(.caption).padding(.leading, 6).padding(.vertical, 3)
      .help(L.physicsHelp).accessibilityHint(Text(L.physicsHelp))
      GeometryReader { geometry in
        let rowHeight = max(minRowHeight, (geometry.size.height - 18) / Double(PhysicsLane.allCases.count))
        ScrollView(.vertical) {
          HStack(alignment: .top, spacing: 0) {
            VStack(spacing: 0) {
              Text(L.physicsAtCursor).font(.caption).foregroundStyle(.secondary)
                .frame(maxWidth: .infinity, alignment: .trailing).padding(.trailing, 6).frame(height: 18)
              ForEach(PhysicsLane.allCases, id: \.self) { lane in
                row(lane, height: rowHeight, current: current, scale: scales[lane.scaleGroup] ?? 1)
              }
            }
            .frame(width: nameWidth)
            VStack(spacing: 0) {
              ruler.frame(height: 18)
              timeline(samples, rowHeight: rowHeight, window: window, scales: scales, ruler: ruler)
                .frame(height: rowHeight * Double(PhysicsLane.allCases.count))
            }
          }
          .padding(.trailing, 8)
        }
      }
    }
    .background(Theme.wellBackground)
  }

  private func row(_ lane: PhysicsLane, height: Double, current: PhysicsV1?, scale: Double) -> some View {
    let reading = current.map(lane.readout) ?? L.sensorValueNoSignal
    let range = lane.digital ? "" : " · ±" + String(format: "%.4g", scale)
    return HStack(spacing: 3) {
      RoundedRectangle(cornerRadius: 1).fill(lane.tint).frame(width: 3, height: 10)
      Text(lane.title).font(.system(size: 11, weight: .medium)).lineLimit(1)
      Spacer(minLength: 0)
      Text(reading).font(.system(size: 10, weight: .semibold, design: .monospaced))
        .foregroundStyle(current == nil ? Color.secondary : Color.primary)
        .fixedSize()
    }
    .padding(.horizontal, 4).frame(height: height)
    .help(lane.title + " · " + reading + range)
    .accessibilityElement(children: .ignore)
    .accessibilityLabel(Text(lane.title))
    .accessibilityValue(Text(reading))
    .accessibilityAddTraits(.updatesFrequently)
  }

  private func timeline(
    _ samples: [PhysicsV1], rowHeight: Double, window: PhysicsWindow, scales: [PhysicsLane: Double],
    ruler: AnalyzerRuler
  ) -> some View {
    Canvas { g, size in
      let w = size.width
      func x(_ tick: UInt64) -> Double {
        Double(max(tick, window.start) - window.start) * w / Double(window.span)
      }
      for (xx, _) in ruler.axis(width: w) {
        g.seg([p(xx, 0), p(xx, size.height)], Theme.hairline.opacity(0.6), 0.6, [3, 3])
      }
      for (i, lane) in PhysicsLane.allCases.enumerated() {
        let middle = rowHeight * (Double(i) + 0.5)
        let bottom = middle + rowHeight / 2
        let scale = scales[lane.scaleGroup] ?? 1
        g.seg([p(0, bottom), p(w, bottom)], Theme.hairline.opacity(0.7), 0.5)
        if !lane.digital {
          g.seg([p(0, middle), p(w, middle)], Theme.hairline, 0.6, [2, 3])
        }
        var trace = Path()
        var y = middle
        for (index, sample) in samples.enumerated() {
          let v = lane.value(sample)
          let level = lane.digital ? 2 * v - 1 : v / scale
          y = middle - level * rowHeight * 0.35
          let point = p(x(sample.ticks), y)
          if index > 0 && PhysicsWindow.adjacent(samples[index - 1], sample) {
            trace.addLine(to: point)
          } else {
            trace.move(to: point)
          }
          trace.addLine(to: p(x(min(window.end, sample.ticks + PhysicsV1.stepTicks)), y))
        }
        g.stroke(trace, with: .color(lane.tint), lineWidth: 1.3)
        if window.current(samples) != nil { g.oval(x(window.end), y, 2, 2, lane.tint) }
      }
      let marker = min(x(window.end), w - 0.5)
      g.seg([p(marker, 0), p(marker, size.height)], Color.accentColor, 1.5)
    }
    .clipped()
    .accessibilityHidden(true)
    .help(L.physicsHelp + " " + L.physicsKeys)
  }
}
