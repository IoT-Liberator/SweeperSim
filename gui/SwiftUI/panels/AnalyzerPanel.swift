// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

extension Channel {
  var tint: Color {
    switch self {
    case .console: return adaptive(0x546a88, 0x9fb3cc)
    case .rx: return blue
    case .tx: return orange
    case .spi: return turquoise
    case .drdy: return violet
    case .left: return adaptive(0x3563ac, 0x7fa8f0)
    case .right: return adaptive(0x0d8872, 0x4fd6b8)
    case .keys, .bumper: return violet
    case .uart0Tx: return orange
    case .uart0Rx: return blue
    case .scanner: return turquoise
    }
  }
}


private enum L {
  static let logic = String(localized: "Logic analyzer")
  static let bytes = String(localized: "Bytes")
  static let tab = String(localized: "Analyzer view")
  static let window = String(localized: "Time window")
  static let lastTransfer = String(localized: "Last transfer")
  static let latestSample = String(localized: "Latest sample")
  static let domains = String(localized: "Analyzer domains")
  static let previous = String(localized: "Previous window")
  static let next = String(localized: "Next window")
  static let position = String(localized: "Position in time")
  static let none = String(localized: "No transfers recorded yet")
  static let notRecorded = String(localized: "Not recorded")
  static let stopped = String(localized: "Recording stopped")
  static let started = String(localized: "Recording started")
  static func gap(_ gap: TraceGaps.Gap) -> String {
    func at(_ tick: UInt64) -> String { String(format: "%.3f ms", Double(tick) / 72_000) }
    guard let to = gap.to else { return String(localized: "Recording stopped at \(at(gap.from))") }
    return String(localized: "Not recorded from \(at(gap.from)) to \(at(to))")
  }
  static let missingList = String(localized: "The analyzer channel list could not be read.")
  static let noDomain = String(localized: "Both domains are hidden. Turn one on to see its channels.")
  static let notTracing = String(localized: "Starts recording when a simulation runs.")
  static let hiddenSelected = String(localized: "Select a channel in the list.")
  static let time = String(localized: "Time (ms)")
  static let data = String(localized: "Data / MOSI")
  static let miso = String(localized: "MISO")
  static let direction = String(localized: "Dir")
  static let burstBytes = String(localized: "Bytes")
  static let ascii = String(localized: "ASCII")
  static let mcuToggleTip = String(localized: "Show or hide the MCU channels (⌥⌘M)")
  static let linuxToggleTip = String(localized: "Show or hide the Linux channels (⌥⌘L)")
  static let transferNote = String(localized:
    "Marks show transfers, not reconstructed electrical signals. UART TX uses the end of the CPU batch, SPI2 the time inside the batch. The Linux channels sit on the MCU clock through the link: UART0 TX at the guest's own timer, UART0 RX when the byte was queued, the scanner stream in bursts of consecutive 0.5 ms slices; before the MCU started they are at 0.")
  static func ms(_ n: UInt64) -> String {
    n < ticksPerMS ? String(localized: "\(n / 72) µs") : n < 72_000_000
      ? String(localized: "\(n / ticksPerMS) ms") : String(localized: "\(n / 72_000_000) s")
  }
}

/// Where an analyzer channel's data comes from in the recording, if anywhere.
private struct Source {
  let channel: Channel
  let miso: Bool
  /// Further channels drawn in the same lane (the other direction).
  var more: [Channel] = []
  var channels: [Channel] { [channel] + more }
}

private func source(for id: String) -> Source? {
  switch id {
  case "u1": return Source(channel: .console, miso: false)
  case "u2r": return Source(channel: .rx, miso: false)
  case "u2t": return Source(channel: .tx, miso: false)
  case "mosi": return Source(channel: .spi, miso: false)
  case "miso": return Source(channel: .spi, miso: true)
  case "drdy": return Source(channel: .drdy, miso: false)
  case "pe9": return Source(channel: .left, miso: false)
  case "pe11": return Source(channel: .right, miso: false)
  case "u0": return Source(channel: .uart0Tx, miso: false, more: [.uart0Rx])
  case "lds": return Source(channel: .scanner, miso: false)
  case "btn": return Source(channel: .keys, miso: false)
  default: return nil
  }
}

private struct Lane: Identifiable {
  enum Kind { case header, channel }
  let id: String
  let kind: Kind
  let title: String
  let domain: String
  let color: Color
  let source: Source?
  let kindName: String
}

private func domainColor(_ id: String) -> Color {
  id == "linux" ? Theme.linuxDomain : Theme.mcuDomain
}

struct AnalyzerPanel: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun
  @ObservedObject var state: AnalyzerState

  private var recording: Recording { run.mcuRecording }

  // MARK: Model

  private var lanes: [Lane] {
    guard run.hasBoard, case .success(let list) = ui.channelList else { return [] }
    var result = [Lane]()
    for domain in list.domains {
      guard (domain.id == "mcu" && state.showMCU) || (domain.id == "linux" && state.showLinux)
      else { continue }
      result.append(
        Lane(
          id: "domain-" + domain.id, kind: .header,
          title: domain.id != "linux" || run.hasLinux ? domain.label
            : run.isBench ? "\(Strings.linux) · \(Strings.notSimulated)" : "AP",
          domain: domain.id,
          color: domainColor(domain.id), source: nil, kindName: ""))
      if domain.id == "linux" && run.isBench { continue }
      for channel in list.channels where channel.domain == domain.id {
        let src = source(for: channel.id)
        // The bench records fewer channels; the others would read as silent.
        if run.isBench, let src, !src.channel.onBench { continue }
        let color: Color
        if let src {
          color = src.miso ? adaptive(0x087887, 0x55d3e2) : src.channel.tint
        } else {
          color = domainColor(domain.id).opacity(0.6)
        }
        result.append(
          Lane(
            id: channel.id, kind: .channel, title: channel.name, domain: domain.id, color: color,
            source: src, kindName: channel.kind))
      }
    }
    return result
  }

  private var last: UInt64 {
    analyzerLastTick(
      transfer: recording.all.last?.tick, physics: run.physics.latest?.ticks,
      cursor: state.cursor, followingPhysics: false)
  }
  private var end: UInt64 { min(state.cursor ?? last, max(last, 1)) }
  private var start: UInt64 { end > state.span ? end - state.span : 0 }
  private var rowHeight: Double {
    if case .success(let list) = ui.channelList { return list.layout.rowHeightPx }
    return 15
  }
  private var nameWidth: Double {
    if case .success(let list) = ui.channelList { return list.layout.nameColumnPx }
    return 132
  }

  /// The selected channel, or the first one that has a source.
  private func selection(_ lanes: [Lane]) -> Lane? {
    let channels = lanes.filter { $0.kind == .channel }
    return channels.first { $0.id == state.selected } ?? channels.first { $0.source != nil }
  }

  // MARK: Body

  var body: some View {
    let lanes = lanes
    VStack(spacing: 0) {
      header
      Divider()
      if !run.hasBoard || state.tab == .physics {
        PhysicsPanel(
          history: run.physics, cursor: $state.cursor, span: state.span,
          transfer: recording.all.last?.tick, nameWidth: nameWidth, rowHeight: rowHeight)
      } else {
        if state.tab == .logic { logic(lanes) } else { bytes(lanes) }
        Divider()
        AnalyzerPlayback(
          cursor: $state.cursor, span: state.span, last: last,
          empty: recording.all.isEmpty ? (run.running ? L.none : L.notTracing) : nil)
      }
    }
  }

  private var header: some View {
    HStack(spacing: 8) {
      Picker(L.tab, selection: run.hasBoard ? $state.tab : .constant(.physics)) {
        if run.hasBoard {
          Text(L.logic).tag(AnalyzerTab.logic)
          Text(L.bytes).tag(AnalyzerTab.bytes)
        }
        Text(Strings.physics).tag(AnalyzerTab.physics)
      }
      .pickerStyle(.segmented).labelsHidden().fixedSize()
      Spacer(minLength: 4)
      Menu {
        Picker(L.window, selection: $state.span) {
          ForEach([1, 5, 20, 100, 1000], id: \.self) { n in
            Text(L.ms(UInt64(n) * ticksPerMS)).tag(UInt64(n) * ticksPerMS)
          }
        }
      } label: {
        Text(L.ms(state.span))
      }
      .menuStyle(.borderlessButton).fixedSize().help(L.window)
      .accessibilityLabel(Text(L.window))
      if !run.hasBoard || state.tab == .physics {
        Text(String(localized: "Rapier · 400 Hz")).font(.caption).foregroundStyle(.secondary)
      } else {
        ViewThatFits(in: .horizontal) {
          HStack(spacing: 8) {
            Toggle(isOn: $state.showMCU) { Text(Strings.mcu) }
              .toggleStyle(ChipToggleStyle(tint: Theme.mcuDomain, symbol: "cpu"))
              .help(L.mcuToggleTip)
            Toggle(isOn: $state.showLinux) { Text(run.hasLinux ? Strings.linux : "AP") }
              .toggleStyle(ChipToggleStyle(tint: Theme.linuxDomain, symbol: "terminal"))
              .help(L.linuxToggleTip).disabled(run.isBench)
          }.fixedSize()
          Menu {
            Toggle(Strings.mcu, isOn: $state.showMCU).help(L.mcuToggleTip)
            Toggle(run.hasLinux ? Strings.linux : "AP", isOn: $state.showLinux).help(L.linuxToggleTip)
          } label: {
            Label(L.domains, systemImage: "line.3.horizontal.decrease.circle").labelStyle(.iconOnly)
          }
          .menuStyle(.borderlessButton).fixedSize().help(L.domains)
        }
      }
    }
    .padding(.horizontal, 10).frame(height: 34)
  }

  // MARK: Logic analyzer

  private func logic(_ lanes: [Lane]) -> some View {
    Group {
      if case .failure(let error) = ui.channelList {
        VStack(spacing: 4) {
          Text(L.missingList).foregroundStyle(.secondary)
          Text(error.localizedDescription).font(.caption).foregroundStyle(.secondary)
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity)
      } else if lanes.isEmpty {
        Text(L.noDomain).foregroundStyle(.secondary).frame(maxWidth: .infinity, maxHeight: .infinity)
      } else {
        ScrollView(.vertical) {
          HStack(alignment: .top, spacing: 0) {
            VStack(spacing: 0) {
              Color.clear.frame(height: 18)
              ForEach(lanes) { lane in nameRow(lane) }
            }
            .frame(width: nameWidth)
            VStack(spacing: 0) {
              ruler.frame(height: 18)
              timeline(lanes)
                .frame(height: rowHeight * Double(lanes.count))
            }
          }
          .padding(.trailing, 8)
        }
        .background(Theme.wellBackground)
      }
    }
  }

  private func value(of lane: Lane) -> String? {
    guard let src = lane.source else { return nil }
    // The newest transfer at the cursor, over the lane's channels.
    var newest: Transfer?
    for channel in src.channels {
      let events = recording.channels[channel] ?? []
      let hi = events.insertionIndex(for: end + 1)
      if hi > 0, newest.map({ events[hi - 1].tick >= $0.tick }) ?? true { newest = events[hi - 1] }
    }
    // A value from before an unrecorded span says nothing about the cursor.
    guard let e = newest, !run.traceGaps.interrupts(e.tick, end) else { return "—" }
    if e.channel.level { return String(e.a) }
    return hexByte[Int(src.miso ? e.b : e.a)]
  }

  @ViewBuilder private func nameRow(_ lane: Lane) -> some View {
    switch lane.kind {
    case .header:
      Text(lane.title).font(.system(size: 10, weight: .bold)).foregroundStyle(lane.color)
        .frame(maxWidth: .infinity, alignment: .leading).padding(.horizontal, 6)
        .frame(height: rowHeight)
        .accessibilityAddTraits(.isHeader)
    case .channel:
      let isSelected = selection(lanes)?.id == lane.id
      let current = value(of: lane)
      Button {
        state.selected = lane.id
      } label: {
        HStack(spacing: 4) {
          RoundedRectangle(cornerRadius: 1).fill(lane.color).frame(width: 3, height: 10)
          Text(lane.title).font(.system(size: 11, weight: .medium)).lineLimit(1)
            .foregroundStyle(lane.source == nil ? Color.secondary : Color.primary)
          Spacer(minLength: 2)
          if let current {
            Text(current).font(.system(size: 10, weight: .semibold, design: .monospaced))
              .foregroundStyle(lane.color)
          }
        }
        .padding(.horizontal, 6).frame(height: rowHeight)
        .background(isSelected ? Color.accentColor.opacity(0.18) : .clear)
        .contentShape(Rectangle())
      }
      .buttonStyle(.plain)
      .help(lane.title + (lane.source == nil ? " · " + Strings.noSignal : ""))
      .accessibilityElement(children: .ignore)
      .accessibilityLabel(
        Text("\(lane.title), \(lane.domain == "linux" ? Strings.linux : Strings.mcu)"))
      .accessibilityValue(Text(current ?? Strings.noSignal))
      .accessibilityAddTraits(isSelected ? [.isButton, .isSelected] : .isButton)
    }
  }

  private var ruler: AnalyzerRuler { AnalyzerRuler(start: start, span: state.span) }
}

/// Both timelines use the same tick-to-pixel scale and marks.
struct AnalyzerRuler: View {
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
        String(format: "%.*f %@", decimals, value, suffix)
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

extension AnalyzerPanel {
  private func timeline(_ lanes: [Lane]) -> some View {
    let rec = recording
    let span = state.span
    let start = start
    let end = end
    let rowH = rowHeight
    return Canvas { g, size in
      let w = size.width
      func x(_ tick: UInt64) -> Double { Double(tick - start) / Double(span) * w }
      for (xx, _) in ruler.axis(width: w) {
        g.seg([p(xx, 0), p(xx, size.height)], Theme.hairline.opacity(0.6), 0.6, [3, 3])
      }
      for (i, lane) in lanes.enumerated() {
        let y = Double(i) * rowH + rowH / 2
        g.seg([p(0, y + rowH / 2), p(w, y + rowH / 2)], Theme.hairline.opacity(0.7), 0.5)
        guard lane.kind == .channel else {
          g.rect(0, y - rowH / 2, w, rowH, lane.color.opacity(0.10))
          continue
        }
        guard let src = lane.source else {
          g.label(Strings.noSignal, 6, y, 10, .secondary, .regular, .leading)
          continue
        }
        for c in src.channels {
        let col = src.more.isEmpty ? lane.color : c.tint
        let events = rec.channels[c] ?? []
        let lo = events.insertionIndex(for: start)
        let hi = events.insertionIndex(for: end + 1)
        let half = min(5.0, rowH * 0.34)
        if c.level {
          var level = lo == 0 ? UInt8(0) : events[lo - 1].a
          func yy(_ v: UInt8) -> Double { y + (v == 0 ? half : -half) }
          var path = [p(0, yy(level))]
          for e in events[lo..<hi] {
            path += [p(x(e.tick), yy(level)), p(x(e.tick), yy(e.a))]
            level = e.a
          }
          path.append(p(x(end), yy(level)))
          g.seg(path, col, 1.3)
        } else {
          var j = lo
          while j < hi {
            let event = events[j]
            let xx = x(event.tick)
            var next = j + 1
            while next < hi && x(events[next].tick) - xx < 1.6 { next += 1 }
            let width = (next < hi ? x(events[next].tick) : w) - xx
            // A burst stands for its bytes; the others for one each.
            let count = c.burst ? events[j..<next].reduce(0) { $0 + Int($1.b) } : next - j
            let text = count > 1 ? "\(count) B" : hexByte[Int(src.miso ? event.b : event.a)]
            let labelWidth = Double(8 + 6 * text.count)
            g.seg([p(xx, y - half), p(xx, y + half)], col, count > 1 ? 2.2 : 1.3)
            if width > labelWidth + 3 {
              g.rect(xx + 1.5, y - half, labelWidth, half * 2, col.opacity(0.14), 2)
              g.label(text, xx + labelWidth / 2 + 1.5, y, 10, col, .semibold, .center, true)
            }
            j = next
          }
        }
        }
      }
      // Spans that were not recorded cover whatever was carried across them.
      for gap in run.traceGaps.gaps where gap.from < end && (gap.to ?? end) > start {
        let left = x(max(gap.from, start)), right = x(min(gap.to ?? end, end))
        g.rect(left, 0, max(right - left, 1), size.height, Theme.wellBackground)
        g.rect(left, 0, max(right - left, 1), size.height, Color.secondary.opacity(0.16))
        for (edge, text, inside) in [(gap.from, L.stopped, 1.0), (gap.to, L.started, -1.0)]
          .compactMap({ edge, text, side in edge.map { ($0, text, side) } })
        where edge > start && edge < end {
          g.seg([p(x(edge), 0), p(x(edge), size.height)], Color.secondary, 1)
          if right - left > 260 { g.label(text, x(edge) + inside * 4, 9, 10, .primary, .regular, inside > 0 ? .leading : .trailing) }
        }
        if right - left > 80 { g.label(L.notRecorded, (left + right) / 2, size.height / 2, 11, .primary, .semibold, .center) }
      }
      // Before the first full window, the cursor is still inside the ruler.
      let marker = min(x(end), w - 0.5)
      g.seg([p(marker, 0), p(marker, size.height)], Color.accentColor, 1.5)
    }
    .accessibilityHidden(true)
    .help(L.transferNote)
  }

  // MARK: Bytes

  /// The newest 300 transfers at the cursor over a lane's channels, newest
  /// first, with how many there are up to the cursor and in all.
  private func newest(_ src: Source) -> (page: [Transfer], shown: Int, total: Int) {
    var shown = 0
    var total = 0
    var page = [Transfer]()
    for channel in src.channels {
      let events = recording.channels[channel] ?? []
      let hi = events.insertionIndex(for: end + 1)
      shown += hi
      total += events.count
      page += events[max(0, hi - 300)..<hi]
    }
    page = Array(page.sorted { ($0.tick, $0.id) > ($1.tick, $1.id) }.prefix(300))
    return (page, shown, total)
  }

  private func bytes(_ lanes: [Lane]) -> some View {
    Group {
      if let lane = selection(lanes), let src = lane.source {
        let (page, shown, total) = newest(src)
        VStack(spacing: 0) {
          HStack(spacing: 6) {
            Text(lane.title).font(.callout.weight(.semibold)).foregroundStyle(lane.color)
            Spacer()
            Text("\(shown) / \(total)").font(.caption.monospacedDigit()).foregroundStyle(.secondary)
          }
          .padding(.horizontal, 10).frame(height: 24)
          byteRow(
            L.time, L.data,
            src.channel == .spi ? L.miso : src.channel.burst ? L.burstBytes : src.more.isEmpty ? "" : L.direction,
            L.ascii, header: true)
          Divider()
          if let gap = run.traceGaps.gaps.last(where: { $0.from <= end }), page.first.map({ gap.from >= $0.tick }) ?? true {
            gapRow(gap)
          }
          if page.isEmpty {
            Text(L.none).foregroundStyle(.secondary).frame(maxWidth: .infinity, maxHeight: .infinity)
          } else {
            ScrollView {
              LazyVStack(spacing: 0) {
                ForEach(Array(page.enumerated()), id: \.element.id) { i, t in
                  // Rows run newest first: a span between this row and the
                  // newer one is listed above it.
                  if i > 0 {
                    ForEach(run.traceGaps.begun(from: t.tick, before: page[i - 1].tick), id: \.from) { gapRow($0) }
                  }
                  let printable = t.a >= 32 && t.a <= 126 && src.channel != .spi && !t.channel.level
                  byteRow(
                    String(format: "%.3f", Double(t.tick) / 72_000),
                    hexByte[Int(t.a)],
                    src.channel == .spi ? hexByte[Int(t.b)] : t.channel.burst ? String(t.b)
                      : src.more.isEmpty ? "" : (t.channel == .uart0Tx ? "TX" : "RX"),
                    printable ? String(UnicodeScalar(t.a)) : "·", header: false)
                }
              }
            }
          }
        }
        .background(Theme.wellBackground)
      } else if let lane = selection(lanes) {
        VStack(spacing: 4) {
          Text(lane.title).font(.callout.weight(.semibold))
          Text(Strings.noSignal).foregroundStyle(.secondary)
        }
        .frame(maxWidth: .infinity, maxHeight: .infinity).background(Theme.wellBackground)
      } else {
        Text(lanes.isEmpty ? L.noDomain : L.hiddenSelected).foregroundStyle(.secondary)
          .frame(maxWidth: .infinity, maxHeight: .infinity).background(Theme.wellBackground)
      }
    }
  }

  private func gapRow(_ gap: TraceGaps.Gap) -> some View {
    Text(L.gap(gap)).font(.system(size: 11, weight: .semibold)).foregroundStyle(.secondary)
      .frame(maxWidth: .infinity).frame(height: 18).background(Color.secondary.opacity(0.16))
  }

  private func byteRow(_ a: String, _ b: String, _ c: String, _ d: String, header: Bool)
    -> some View
  {
    HStack(spacing: 8) {
      Text(a).frame(width: 90, alignment: .trailing)
      Text(b).frame(width: 90, alignment: .leading)
      Text(c).frame(width: 60, alignment: .leading)
      Text(d).frame(maxWidth: .infinity, alignment: .leading)
    }
    .font(.system(size: 11, weight: header ? .semibold : .regular, design: .monospaced))
    .foregroundStyle(header ? Color.secondary : Color.primary)
    .padding(.horizontal, 10).frame(height: 18)
  }
}

/// The same playback control and optional cursor drive all three tabs.
struct AnalyzerPlayback: View {
  @Binding var cursor: UInt64?
  let span, last: UInt64
  let empty: String?
  var physics = false
  private var end: UInt64 { min(cursor ?? last, max(last, 1)) }

  var body: some View {
    HStack(spacing: 8) {
      Button {
        cursor = end > span ? end - span : 0
      } label: {
        Image(systemName: "chevron.left")
      }
      .disabled(end <= span).help(L.previous).accessibilityLabel(Text(L.previous))
      Slider(
        value: Binding(get: { Double(end) }, set: { cursor = UInt64($0) }),
        in: 0...Double(max(last, 1))
      )
      .controlSize(.small).disabled(empty != nil)
      .accessibilityLabel(Text(L.position))
      Button {
        cursor = min(last, end + span)
      } label: {
        Image(systemName: "chevron.right")
      }
      .disabled(end >= last).help(L.next).accessibilityLabel(Text(L.next))
      Group {
        if let empty {
          Text(empty).foregroundStyle(.secondary)
        } else {
          Text(String(format: "%.3f ms", Double(end) / 72_000)).monospacedDigit()
        }
      }
      .font(.caption).lineLimit(1)
      Button {
        cursor = nil
      } label: {
        Label(physics ? L.latestSample : L.lastTransfer, systemImage: "arrow.right.to.line")
      }
      .disabled(cursor == nil)
      .font(.caption)
    }
    .buttonStyle(.borderless)
    .padding(.horizontal, 10).frame(height: 30)
  }
}
