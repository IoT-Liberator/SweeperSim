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

private func gapText(_ gap: TraceGaps.Gap) -> String {
  guard let to = gap.to else { return L.analyzerStoppedAt(time: Units.analyzerMilliseconds(gap.from)) }
  return L.analyzerNotRecordedRange(
    from: Units.analyzerMilliseconds(gap.from), to: Units.analyzerMilliseconds(to))
}

private func spanText(_ n: UInt64) -> String {
  n < ticksPerMS ? "\(n / 72) µs" : n < 72_000_000 ? "\(n / ticksPerMS) ms" : "\(n / 72_000_000) s"
}

private struct Lane: Identifiable {
  enum Kind { case header, channel }
  let id: String
  let kind: Kind
  let title: String
  let domain: String
  let color: Color
  var entry: ChannelList.Entry? = nil
}

private func domainColor(_ id: String) -> Color {
  id == "linux" ? Theme.linuxDomain : Theme.mcuDomain
}

struct AnalyzerPanel: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject var state: AnalyzerState
  /// In its own window there is no button for one.
  var detached = false

  // MARK: Model

  /// The Linux processor's lanes first, each group in the order of the list.
  private var lanes: [Lane] {
    var result = [Lane]()
    for domain in ["linux", "mcu"] {
      let linux = domain == "linux"
      guard linux ? state.showLinux : state.showMCU && run.motorController else { continue }
      let running = !linux || (run.hasBoard && !run.isBench)
      result.append(
        Lane(
          id: "domain-" + domain, kind: .header,
          title: !linux ? L.termMcu
            : running ? L.termLinuxCpu : "\(L.termLinuxCpu) · \(L.statusNotSimulated)",
          domain: domain, color: domainColor(domain)))
      guard running else { continue }
      for entry in ChannelList.shared.channels where entry.isLinux == linux {
        result.append(
          Lane(
            id: entry.id, kind: .channel, title: run.names.title(entry.id) ?? "", domain: domain,
            color: entry.isReply ? adaptive(0x087887, 0x55d3e2) : entry.channel.tint, entry: entry))
      }
    }
    return result
  }

  /// The window on screen. Finding the newest transfer asks every channel, so
  /// it is found once for a drawing of the panel.
  private struct Times {
    let last, end, start: UInt64
  }
  private var times: Times {
    let last = run.newestTransferTick
    let end = min(state.cursor ?? last, max(last, 1))
    return Times(last: last, end: end, start: end > state.span ? end - state.span : 0)
  }
  private let rowHeight = 15.0
  private let nameWidth = 132.0

  private func selection(_ lanes: [Lane]) -> Lane? {
    lanes.first { $0.kind == .channel && $0.id == state.selected }
  }

  // MARK: Body

  var body: some View {
    let lanes = lanes
    let times = times
    VStack(spacing: 0) {
      AnalyzerHeader(run: run, state: state, detached: detached)
      Divider()
      if state.tab == .logic { logic(lanes, times) } else { bytes(lanes, times) }
      Divider()
      TimelinePlayback(
        cursor: $state.cursor, span: state.span, last: times.last,
        empty: run.mcuTransfers == 0 ? (run.running ? L.analyzerEmpty : L.analyzerStarts) : nil)
    }
  }

  // MARK: Logic analyzer

  private func logic(_ lanes: [Lane], _ times: Times) -> some View {
    let ruler = TimelineRuler(start: times.start, span: state.span)
    return Group {
      if lanes.isEmpty {
        Text(L.analyzerTurnOn).foregroundStyle(.secondary).frame(maxWidth: .infinity, maxHeight: .infinity)
      } else {
        ScrollView(.vertical) {
          HStack(alignment: .top, spacing: 0) {
            VStack(spacing: 0) {
              Color.clear.frame(height: 18)
              ForEach(lanes) { lane in nameRow(lane, lanes, times.end) }
            }
            .frame(width: nameWidth)
            VStack(spacing: 0) {
              ruler.frame(height: 18)
              timeline(lanes, times, ruler)
                .frame(height: rowHeight * Double(lanes.count))
            }
          }
          .padding(.trailing, 8)
        }
        .background(Theme.wellBackground)
      }
    }
  }

  private func value(of lane: Lane, at end: UInt64) -> String? {
    guard let entry = lane.entry else { return nil }
    let newest = run.transfers(entry.channel, upTo: end, limit: 1).rows.last
    // A value from before an unrecorded span says nothing about the cursor.
    guard let e = newest, !run.traceGaps.interrupts(e.tick, end) else { return "—" }
    if e.channel.level { return String(e.a) }
    return hexByte[Int(entry.isReply ? e.b : e.a)]
  }

  @ViewBuilder private func nameRow(_ lane: Lane, _ lanes: [Lane], _ end: UInt64) -> some View {
    switch lane.kind {
    case .header:
      Text(lane.title).font(.caption.weight(.bold)).foregroundStyle(lane.color)
        .frame(maxWidth: .infinity, alignment: .leading).padding(.horizontal, 6)
        .frame(height: rowHeight)
        .accessibilityAddTraits(.isHeader)
    case .channel:
      let isSelected = selection(lanes)?.id == lane.id
      let current = value(of: lane, at: end)
      Button {
        state.selected = lane.id
      } label: {
        HStack(spacing: 4) {
          RoundedRectangle(cornerRadius: 1).fill(lane.color).frame(width: 3, height: 10)
          Text(lane.title).font(.subheadline.weight(.medium)).lineLimit(1)
          Spacer(minLength: 2)
          if let current {
            Text(current).font(.system(.caption, design: .monospaced, weight: .semibold))
              .foregroundStyle(lane.color)
          }
        }
        .padding(.horizontal, 6).frame(height: rowHeight)
        .background(isSelected ? Color.accentColor.opacity(0.18) : .clear)
        .contentShape(Rectangle())
      }
      .buttonStyle(.plain)
      .help(lane.title)
      .accessibilityElement(children: .ignore)
      .accessibilityLabel(
        Text("\(lane.title), \(lane.domain == "linux" ? L.termLinuxCpu : L.termMcu)"))
      .accessibilityValue(Text(current ?? L.sensorValueNoSignal))
      .accessibilityAddTraits(isSelected ? [.isButton, .isSelected] : .isButton)
    }
  }
}

/// The tabs, the time span and the channel chips. A view of its own: what the
/// run records does not change it.
private struct AnalyzerHeader: View {
  let run: RobotRun
  @ObservedObject var state: AnalyzerState
  var detached: Bool
  @Environment(\.openWindow) private var openWindow

  var body: some View {
    HStack(spacing: 8) {
      Picker(L.analyzerView, selection: $state.tab) {
        Text(L.analyzerTitle).tag(AnalyzerTab.logic)
        Text(L.analyzerBytes).tag(AnalyzerTab.bytes)
      }
      .pickerStyle(.segmented).labelsHidden().fixedSize()
      Spacer(minLength: 4)
      TimeSpanMenu(span: $state.span)
      ViewThatFits(in: .horizontal) {
        HStack(spacing: 8) {
          Toggle(isOn: $state.showMCU) { Text(L.termMcu) }
            .toggleStyle(ChipToggleStyle(tint: Theme.mcuDomain, symbol: "cpu"))
            .help(L.analyzerToggleMcu)
          Toggle(isOn: $state.showLinux) { Text(L.termLinuxCpu) }
            .toggleStyle(ChipToggleStyle(tint: Theme.linuxDomain, symbol: "terminal"))
            .help(L.analyzerToggleLinux).disabled(run.isBench)
        }.fixedSize()
        Menu {
          Toggle(L.termMcu, isOn: $state.showMCU).help(L.analyzerToggleMcu)
          Toggle(L.termLinuxCpu, isOn: $state.showLinux).help(L.analyzerToggleLinux)
        } label: {
          Label(L.analyzerChannels, systemImage: "line.3.horizontal.decrease.circle").labelStyle(.iconOnly)
        }
        .menuStyle(.borderlessButton).fixedSize().help(L.analyzerChannels)
      }
      if !detached {
        Button {
          openWindow(id: AnalyzerWindow.id)
        } label: {
          Image(systemName: "macwindow")
        }
        .buttonStyle(.borderless)
        .help(L.cmdTip(action: L.analyzerSeparate, shortcut: AppCommand.analyzerWindow.label))
        .accessibilityLabel(Text(L.analyzerSeparate))
      }
    }
    .padding(.horizontal, 10).frame(height: 34)
  }
}

/// The width of a timeline's time window, as a menu.
struct TimeSpanMenu: View {
  @Binding var span: UInt64
  var spans = SharedData.analyzerSpansMS

  var body: some View {
    Menu {
      Picker(L.analyzerTimeSpan, selection: $span) {
        ForEach(spans, id: \.self) { n in
          Text(spanText(n * ticksPerMS)).tag(n * ticksPerMS)
        }
      }
    } label: {
      Text(spanText(span))
    }
    .menuStyle(.borderlessButton).fixedSize().help(L.analyzerTimeSpan)
    .accessibilityLabel(Text(L.analyzerTimeSpan))
  }
}

extension AnalyzerPanel {
  private func timeline(_ lanes: [Lane], _ times: Times, _ ruler: TimelineRuler) -> some View {
    let span = state.span
    let (start, end) = (times.start, times.end)
    let rowH = rowHeight
    let gaps = run.traceGaps.gaps
    let windows = lanes.map { lane in lane.entry.map { run.transfers($0.channel, from: start, through: end) } }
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
        guard let entry = lane.entry, let window = windows[i] else { continue }
        let c = entry.channel, col = lane.color
        let events = window.rows
        let half = min(5.0, rowH * 0.34)
        if c.level {
          var level = window.before?.a ?? 0
          func yy(_ v: UInt8) -> Double { y + (v == 0 ? half : -half) }
          var path = [p(0, yy(level))]
          for e in events {
            path += [p(x(e.tick), yy(level)), p(x(e.tick), yy(e.a))]
            level = e.a
          }
          path.append(p(x(end), yy(level)))
          g.seg(path, col, 1.3)
        } else {
          var j = events.startIndex
          while j < events.endIndex {
            let event = events[j]
            let xx = x(event.tick)
            var next = j + 1
            while next < events.endIndex && x(events[next].tick) - xx < 1.6 { next += 1 }
            let width = (next < events.endIndex ? x(events[next].tick) : w) - xx
            // A burst stands for its bytes; the others for one each.
            let count = c.burst ? events[j..<next].reduce(0) { $0 + Int($1.b) } : next - j
            let text = count > 1 ? "\(count) B" : hexByte[Int(entry.isReply ? event.b : event.a)]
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
      // Spans that were not recorded cover whatever was carried across them.
      for gap in gaps where gap.from < end && (gap.to ?? end) > start {
        let left = x(max(gap.from, start)), right = x(min(gap.to ?? end, end))
        g.rect(left, 0, max(right - left, 1), size.height, Theme.wellBackground)
        g.rect(left, 0, max(right - left, 1), size.height, Color.secondary.opacity(0.16))
        for (edge, text, inside) in [(gap.from, L.analyzerStopped, 1.0), (gap.to, L.analyzerStarted, -1.0)]
          .compactMap({ edge, text, side in edge.map { ($0, text, side) } })
        where edge > start && edge < end {
          g.seg([p(x(edge), 0), p(x(edge), size.height)], Color.secondary, 1)
          if right - left > 260 { g.label(text, x(edge) + inside * 4, 9, 10, .primary, .regular, inside > 0 ? .leading : .trailing) }
        }
        if right - left > 80 { g.label(L.analyzerNotRecorded, (left + right) / 2, size.height / 2, 11, .primary, .semibold, .center) }
      }
      // Before the first full window, the cursor is still inside the ruler.
      let marker = min(x(end), w - 0.5)
      g.seg([p(marker, 0), p(marker, size.height)], Color.accentColor, 1.5)
    }
    .accessibilityHidden(true)
    .help(L.analyzerTimingNote)
  }

  // MARK: Bytes

  /// The newest 300 transfers at the cursor over `channels`, newest first,
  /// with how many there are up to the cursor and in all.
  private func newest(_ channels: [Channel], upTo end: UInt64) -> (page: [Transfer], shown: Int, total: Int) {
    var shown = 0
    var total = 0
    var page = [Transfer]()
    for channel in channels {
      let (rows, upto) = run.transfers(channel, upTo: end, limit: 300)
      shown += upto
      total += run.transfers(channel, upTo: .max, limit: 0).upto
      page += rows
    }
    page = Array(page.sorted { ($0.tick, $0.id) > ($1.tick, $1.id) }.prefix(300))
    return (page, shown, total)
  }

  private func bytes(_ lanes: [Lane], _ times: Times) -> some View {
    let end = times.end
    let listed = lanes.compactMap(\.entry)
    let one = selection(lanes)?.entry
    var channels = [Channel]()
    for entry in one.map({ [$0] }) ?? listed where !channels.contains(entry.channel) {
      channels.append(entry.channel)
    }
    let (page, shown, total) = newest(channels, upTo: end)
    let all = one == nil
    return Group {
      if lanes.isEmpty {
        Text(L.analyzerTurnOn).foregroundStyle(.secondary).frame(maxWidth: .infinity, maxHeight: .infinity)
      } else {
        VStack(spacing: 0) {
          HStack(spacing: 6) {
            Picker(L.analyzerOneChannel, selection: $state.selected) {
              Text(L.analyzerAllChannels).tag(String?.none)
              ForEach(listed) { Text(run.names.title($0.id) ?? "").tag(String?.some($0.id)) }
            }
            .labelsHidden().fixedSize().controlSize(.small)
            Spacer()
            Text("\(shown) / \(total)").font(.caption.monospacedDigit()).foregroundStyle(.secondary)
          }
          .padding(.horizontal, 10).frame(height: 26)
          byteRow(
            L.analyzerTimeColumn, all ? L.analyzerChannelColumn : nil, L.analyzerData, "MISO", "ASCII",
            header: true)
          Divider()
          if let gap = run.traceGaps.gaps.last(where: { $0.from <= end }), page.first.map({ gap.from >= $0.tick }) ?? true {
            gapRow(gap)
          }
          if page.isEmpty {
            Text(L.analyzerEmpty).foregroundStyle(.secondary).frame(maxWidth: .infinity, maxHeight: .infinity)
          } else {
            ScrollView {
              LazyVStack(spacing: 0) {
                ForEach(Array(page.enumerated()), id: \.element.id) { i, t in
                  // Rows run newest first: a span between this row and the
                  // newer one is listed above it.
                  if i > 0 {
                    ForEach(run.traceGaps.begun(from: t.tick, before: page[i - 1].tick), id: \.from) { gapRow($0) }
                  }
                  let printable = t.a >= 32 && t.a <= 126 && t.channel != .spi && !t.channel.level
                  byteRow(
                    Units.analyzerMilliseconds(t.tick),
                    all ? run.names.of(t.channel) : nil,
                    hexByte[Int(t.a)],
                    // The other byte of an exchange; the bytes a burst stands for.
                    t.channel == .spi ? hexByte[Int(t.b)] : t.channel.burst ? "\(t.b) B" : "",
                    printable ? String(UnicodeScalar(t.a)) : "·", header: false)
                }
              }
            }
          }
        }
        .background(Theme.wellBackground)
      }
    }
  }

  private func gapRow(_ gap: TraceGaps.Gap) -> some View {
    Text(gapText(gap)).font(.subheadline.weight(.semibold)).foregroundStyle(.secondary)
      .frame(maxWidth: .infinity).frame(height: 18).background(Color.secondary.opacity(0.16))
  }

  private func byteRow(_ time: String, _ channel: String?, _ data: String, _ miso: String, _ ascii: String, header: Bool)
    -> some View
  {
    HStack(spacing: 8) {
      Text(time).frame(width: 90, alignment: .trailing)
      if let channel { Text(channel).lineLimit(1).frame(width: 110, alignment: .leading) }
      Text(data).frame(width: 50, alignment: .leading)
      Text(miso).frame(width: 50, alignment: .leading)
      Text(ascii).frame(maxWidth: .infinity, alignment: .leading)
    }
    .font(.system(.subheadline, design: .monospaced, weight: header ? .semibold : .regular))
    .foregroundStyle(header ? Color.secondary : Color.primary)
    .padding(.horizontal, 10).frame(height: 18)
  }
}

/// The analyzer in a window of its own.
struct AnalyzerWindow: View {
  static let id = "analyzer"
  @ObservedObject var ui: RobotUI

  var body: some View {
    AnalyzerPanel(ui: ui, run: ui.run, state: ui.analyzer, detached: true)
      .frame(minWidth: 640, minHeight: 360)
      .background(Theme.panel)
      .onAppear { ui.analyzerDetached = true }
      .onDisappear { ui.analyzerDetached = false }
  }
}
