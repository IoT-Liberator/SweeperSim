// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// Both timelines use the same tick-to-pixel scale and marks.
struct TimelineRuler: View {
  let start, span: UInt64

  // Use one format for the entire axis and measure the widest endpoint label
  // in the actual monospaced-digit font before selecting a 1-2-5 step.
  func axis(width: Double) -> [(Double, String)] {
    guard width > 0 else { return [] }
    let span = Double(span)
    let unit = span < Double(ticksPerMS) ? 72.0 : 72_000.0
    let suffix = unit == 72 ? "µs" : "ms"
    let lo = Double(start) / unit
    let hi = (Double(start) + span) / unit
    let font = NSFont.monospacedDigitSystemFont(ofSize: 10, weight: .regular)
    var step = pow(10.0, floor(log10((hi - lo) / 5)))
    for _ in 0..<40 {
      let decimals = max(0, min(9, Int(ceil(-log10(step)))))
      func label(_ value: Double) -> String {
        "\(Units.fixed(value, decimals)) \(suffix)"
      }
      let widest = max((label(lo) as NSString).size(withAttributes: [.font: font]).width,
                       (label(hi) as NSString).size(withAttributes: [.font: font]).width)
      let spacing = step / (hi - lo) * width
      if spacing >= widest + 10 {
        let first = ceil(lo / step)
        let last = floor(hi / step)
        guard first <= last else { return [] }
        return (0...Int(last - first)).map { i in
          let value = (first + Double(i)) * step
          return ((value - lo) / (hi - lo) * width, label(value))
        }.filter { $0.0 >= widest / 2 && $0.0 <= width - widest / 2 }
      }
      let magnitude = pow(10.0, floor(log10(step)))
      let normalized = step / magnitude
      step = normalized < 1.5 ? 2 * magnitude : normalized < 3.5 ? 5 * magnitude : 10 * magnitude
    }
    return []
  }

  var body: some View {
    Canvas { g, size in
      for (x, text) in axis(width: size.width) {
        g.draw(Text(text).font(.system(size: 10).monospacedDigit()).foregroundStyle(.secondary),
               at: CGPoint(x: x, y: 9), anchor: .center)
      }
    }
    .accessibilityHidden(true)
  }
}

/// The playback control of a timeline: its optional cursor over the window.
struct TimelinePlayback: View {
  @Binding var cursor: UInt64?
  let span, last: UInt64
  let empty: String?
  /// What the button that follows the run again is called.
  var live = L.analyzerLatest
  private var end: UInt64 { min(cursor ?? last, max(last, 1)) }

  var body: some View {
    HStack(spacing: 8) {
      Button {
        cursor = end > span ? end - span : 0
      } label: {
        Image(systemName: "chevron.left")
      }
      .disabled(end <= span).help(L.analyzerPrevious).accessibilityLabel(Text(L.analyzerPrevious))
      Slider(
        value: Binding(get: { Double(end) }, set: { cursor = UInt64($0) }),
        in: 0...Double(max(last, 1))
      )
      .controlSize(.small).disabled(empty != nil)
      .accessibilityLabel(Text(L.analyzerPosition))
      Button {
        cursor = min(last, end + span)
      } label: {
        Image(systemName: "chevron.right")
      }
      .disabled(end >= last).help(L.analyzerNext).accessibilityLabel(Text(L.analyzerNext))
      Group {
        if let empty {
          Text(empty).foregroundStyle(.secondary)
        } else {
          Text(Units.analyzerMilliseconds(end) + " ms").monospacedDigit()
        }
      }
      .font(.caption).lineLimit(1)
      Button {
        cursor = nil
      } label: {
        Label(live, systemImage: "arrow.right.to.line")
      }
      .disabled(cursor == nil)
      .font(.caption)
    }
    .buttonStyle(.borderless)
    .padding(.horizontal, 10).frame(height: 30)
  }
}
