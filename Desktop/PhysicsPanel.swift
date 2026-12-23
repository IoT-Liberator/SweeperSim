// SPDX-License-Identifier: Apache-2.0
import SwiftUI

private enum L {
  static let none = String(localized: "No physics samples yet")
  static let missing = String(localized: "No physics samples in this window")
  static let legend = String(
    localized: "Body +X forward, +Y left, +Z up · +g at rest · Spring + compressed · Bumper + inward")
  static let detail = String(
    localized: "Axle specific force includes gravity. Positive yaw rate is counterclockwise about body +Z. Positive wheel speed is forward. Spring compression includes preload. Each step holds for 2.5 ms. The dashed line marks zero. Hover over a name for the range. Left and right share a scale.")
  static let atCursor = String(localized: "At cursor")
  static let yes = String(localized: "yes")
  static let no = String(localized: "no")
  static let keys = String(
    localized: "Use the left and right arrows to move by one physics step. Return pins the cursor. Escape leaves the timeline.")
  static func dropped(_ n: UInt64) -> String { String(localized: "\(n) samples dropped") }
  static func earliest(_ tick: UInt64) -> String {
    let ms = String(format: "%.3f", Double(tick) / Double(ticksPerMS))
    return String(localized: "Physics history starts at \(ms) ms")
  }
}

private extension PhysicsLane {
  var title: String {
    switch self {
    case .roll: String(localized: "Roll °")
    case .pitch: String(localized: "Pitch °")
    case .accelX: String(localized: "Accel X m/s²")
    case .accelY: String(localized: "Accel Y m/s²")
    case .accelZ: String(localized: "Accel Z m/s²")
    case .yawRate: String(localized: "Yaw °/s")
    case .springL: String(localized: "Spring L mm")
    case .springR: String(localized: "Spring R mm")
    case .wheelL: String(localized: "Wheel L rpm")
    case .wheelR: String(localized: "Wheel R rpm")
    case .rimL: String(localized: "Rim L m/s")
    case .rimR: String(localized: "Rim R m/s")
    case .loadL: String(localized: "Load L N")
    case .loadR: String(localized: "Load R N")
    case .slipL: String(localized: "Slip L")
    case .slipR: String(localized: "Slip R")
    case .castor: String(localized: "Castor °")
    case .bumper: String(localized: "Bumper mm")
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
    if digital { return v == 0 ? L.no : L.yes }
    let text = String(format: "%.3f", v)
    return text.count <= 8 ? text : String(format: "%.4g", v)
  }
}

/// One observer for the selected tab. Changing the span or moving the cursor
/// on either analyzer uses its existing binding, including while paused.
struct PhysicsPanel: View {
  @ObservedObject var history: PhysicsHistory
  @Binding var cursor: UInt64?
  let span: UInt64
  let transfer: UInt64?
  let nameWidth, rowHeight: Double
  var trailing: Double = 8
  @FocusState private var focused: Bool

  var body: some View {
    let latest = history.latest?.ticks
    let last = analyzerLastTick(
      transfer: transfer, physics: latest, cursor: cursor, followingPhysics: true)
    let window = PhysicsWindow(end: min(cursor ?? last, last), span: span)
    let samples = history.samples(from: window.firstTick, through: window.end)
    VStack(spacing: 0) {
      if let oldest = history.oldest {
        VStack(spacing: 0) {
          if samples.isEmpty {
            VStack(spacing: 4) {
              if history.dropped > 0 { dropped }
              Text(window.end < oldest.ticks ? L.earliest(oldest.ticks) : L.missing)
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
        .accessibilityHint(Text(L.keys))
      } else {
        Text(L.none).foregroundStyle(.secondary)
          .frame(maxWidth: .infinity, maxHeight: .infinity)
          .background(Theme.wellBackground)
      }
      Divider()
      AnalyzerPlayback(
        cursor: $cursor, span: span, last: last,
        empty: latest == nil && transfer == nil ? Strings.noSignal : nil, physics: true)
    }
  }

  private var dropped: some View {
    Label(L.dropped(history.dropped), systemImage: "exclamationmark.triangle")
      .foregroundStyle(Theme.danger)
  }

  private func plots(_ samples: [PhysicsV1], window: PhysicsWindow) -> some View {
    let current = window.current(samples)
    let scales = PhysicsWindow.scales(samples)
    let ruler = AnalyzerRuler(start: window.start, span: window.span)
    return ScrollView(.vertical) {
      VStack(alignment: .leading, spacing: 0) {
        HStack {
          Text(L.legend).foregroundStyle(.secondary)
          if history.dropped > 0 {
            dropped
          }
        }
        .font(.caption).padding(.leading, 6).padding(.vertical, 3)
        .help(L.detail).accessibilityHint(Text(L.detail))
        HStack(alignment: .top, spacing: 0) {
          VStack(spacing: 0) {
            Text(L.atCursor).font(.caption).foregroundStyle(.secondary)
              .frame(maxWidth: .infinity, alignment: .trailing).padding(.trailing, 6).frame(height: 18)
            ForEach(PhysicsLane.allCases, id: \.self) { lane in
              row(lane, current: current, scale: scales[lane.scaleGroup] ?? 1)
            }
          }
          .frame(width: nameWidth)
          VStack(spacing: 0) {
            ruler.frame(height: 18)
            timeline(samples, window: window, scales: scales, ruler: ruler)
              .frame(height: rowHeight * Double(PhysicsLane.allCases.count))
          }
        }
      }
      .padding(.trailing, trailing)
    }
    .background(Theme.wellBackground)
  }

  private func row(_ lane: PhysicsLane, current: PhysicsV1?, scale: Double) -> some View {
    let reading = current.map(lane.readout) ?? Strings.noSignal
    let range = lane.digital ? "" : " · ±" + String(format: "%.4g", scale)
    return HStack(spacing: 3) {
      RoundedRectangle(cornerRadius: 1).fill(lane.tint).frame(width: 3, height: 10)
      Text(lane.title).font(.system(size: 11, weight: .medium)).lineLimit(1)
      Spacer(minLength: 0)
      Text(reading).font(.system(size: 10, weight: .semibold, design: .monospaced))
        .foregroundStyle(current == nil ? Color.secondary : Color.primary)
        .fixedSize()
    }
    .padding(.horizontal, 4).frame(height: rowHeight)
    .help(lane.title + " · " + reading + range)
    .accessibilityElement(children: .ignore)
    .accessibilityLabel(Text(lane.title))
    .accessibilityValue(Text(reading))
    .accessibilityAddTraits(.updatesFrequently)
  }

  private func timeline(
    _ samples: [PhysicsV1], window: PhysicsWindow, scales: [PhysicsLane: Double], ruler: AnalyzerRuler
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
    .help(L.detail + " " + L.keys)
  }
}
