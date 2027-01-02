// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The first line of a lane, then the second.
private let lineTints = [adaptive(0x005e9c, 0x7ad1ff), adaptive(0x924e09, 0xffc56e)]

/// The physics graphs, a lane for each quantity, over the whole height they
/// are given. The span and the cursor are the caller's, and work while paused.
struct PhysicsPanel: View {
  @ObservedObject var history: PhysicsHistory
  @Binding var cursor: UInt64?
  let span: UInt64
  @FocusState private var focused: Bool

  private let namesWidth = 172.0
  private let readingsWidth = 140.0
  /// A lane is no lower than this; below it the lanes scroll.
  private let minRowHeight = 22.0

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
      TimelinePlayback(
        cursor: $cursor, span: span, last: last,
        empty: latest == nil ? L.sensorValueNoSignal : nil, live: L.modelLive)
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
    let lanes = PhysicsLayout.shared.lanes
    return VStack(alignment: .leading, spacing: 0) {
      HStack {
        losses
        Text(L.physicsLegend).foregroundStyle(.secondary).lineLimit(1)
        Spacer(minLength: 8)
        // One heading over both columns of readings.
        Text(L.physicsAtCursor).foregroundStyle(.secondary).fixedSize()
          .frame(width: readingsWidth)
      }
      .font(.caption).padding(.leading, 8).padding(.vertical, 3)
      .help(L.physicsHelp).accessibilityHint(Text(L.physicsHelp))
      GeometryReader { geometry in
        let rowHeight = max(minRowHeight, (geometry.size.height - 18) / Double(lanes.count))
        let width = max(1, geometry.size.width - namesWidth - readingsWidth)
        let drawn = lanes.map { window.plot($0, samples, columns: Int(width)) }
        let ruler = TimelineRuler(start: window.start, span: window.span)
        ScrollView(.vertical) {
          HStack(alignment: .top, spacing: 0) {
            VStack(spacing: 0) {
              Color.clear.frame(height: 18)
              ForEach(lanes.indices, id: \.self) { i in
                name(lanes[i], scale: drawn[i].scale).frame(height: rowHeight)
              }
            }
            .frame(width: namesWidth)
            VStack(spacing: 0) {
              ruler.frame(height: 18)
              timeline(lanes, drawn, rowHeight: rowHeight, ruler: ruler)
                .frame(height: rowHeight * Double(lanes.count))
            }
            VStack(spacing: 0) {
              Color.clear.frame(height: 18)
              ForEach(lanes.indices, id: \.self) { i in
                readings(lanes[i], current: current).frame(height: rowHeight)
              }
            }
            .frame(width: readingsWidth)
          }
        }
      }
    }
    .background(Theme.wellBackground)
  }

  /// The title, with each line's name in its colour, and the scale.
  private func name(_ lane: PhysicsLane, scale: Double) -> some View {
    HStack(spacing: 4) {
      if let title = lane.title { Text(physicsWord(title)) }
      ForEach(Array(zip(lane.lines, lineTints).enumerated()), id: \.offset) { _, pair in
        if let name = pair.0.name { Text(physicsWord(name)).foregroundStyle(pair.1) }
      }
      if !lane.unit.isEmpty { Text(lane.unit).foregroundStyle(.secondary) }
      Spacer(minLength: 2)
      if lane.digital != true {
        Text("±" + String(format: "%.4g", scale)).font(.caption.monospacedDigit())
          .foregroundStyle(.secondary).fixedSize()
      }
    }
    .font(.subheadline.weight(.medium)).lineLimit(1)
    .padding(.horizontal, 6)
    .accessibilityElement(children: .combine)
  }

  /// Each line's value at the cursor, at a place of its own.
  private func readings(_ lane: PhysicsLane, current: PhysicsV1?) -> some View {
    HStack(spacing: 0) {
      ForEach(0..<2, id: \.self) { i in
        let line = i < lane.lines.count ? lane.lines[i] : nil
        let value = current.flatMap { line?.read($0) }
        Text(line == nil ? "" : PhysicsWindow.reading(value, digital: lane.digital == true))
          .foregroundStyle(value == nil ? Color.secondary : lineTints[i])
          .frame(width: (readingsWidth - 8) / 2, alignment: .trailing)
      }
    }
    .font(.system(.subheadline, design: .monospaced, weight: .semibold)).lineLimit(1)
    .frame(width: readingsWidth, alignment: .leading)
    .accessibilityElement(children: .combine)
    .accessibilityAddTraits(.updatesFrequently)
  }

  private func timeline(
    _ lanes: [PhysicsLane], _ drawn: [PhysicsPlot], rowHeight: Double, ruler: TimelineRuler
  ) -> some View {
    Canvas { g, size in
      let w = size.width
      for (xx, _) in ruler.axis(width: w) {
        g.seg([p(xx, 0), p(xx, size.height)], Theme.hairline.opacity(0.6), 0.6, [3, 3])
      }
      for (i, (lane, plot)) in zip(lanes, drawn).enumerated() {
        let middle = rowHeight * (Double(i) + 0.5)
        let bottom = middle + rowHeight / 2
        let digital = lane.digital == true
        g.seg([p(0, bottom), p(w, bottom)], Theme.hairline.opacity(0.7), 0.5)
        if !digital {
          g.seg([p(0, middle), p(w, middle)], Theme.hairline, 0.6, [2, 3])
        }
        for (k, (segments, tint)) in zip(plot.lines, lineTints).enumerated() {
          var trace = Path()
          for segment in segments {
            for (index, point) in segment.enumerated() {
              // Each side of yes or no a little apart, so that both show when alike.
              let y =
                digital
                ? middle - (2 * point.y - 1) * rowHeight * 0.3 + (k == 0 ? -2 : 2)
                : middle - point.y / plot.scale * rowHeight * 0.4
              let at = p(point.x * w, y)
              if index == 0 { trace.move(to: at) } else { trace.addLine(to: at) }
            }
          }
          g.stroke(trace, with: .color(tint), lineWidth: 1.3)
        }
      }
      g.seg([p(w - 0.75, 0), p(w - 0.75, size.height)], Color.accentColor, 1.5)
    }
    .clipped()
    .accessibilityHidden(true)
    .help(L.physicsHelp + " " + L.physicsKeys)
  }
}
