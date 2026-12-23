// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

struct Analyzer: View {
  @ObservedObject var s: Session
  @State private var byteEnd: Int?
  @State private var followConsole = true
  private var tape: [Transfer] {
    if let filter = s.filter { return s.recording.channels[filter] ?? [] }
    return s.recording.all
  }
  private var last: UInt64 {
    analyzerLastTick(
      transfer: tape.last?.tick ?? s.ticks, physics: s.physics.latest?.ticks,
      cursor: s.inspect, followingPhysics: false)
  }
  private var end: UInt64 { s.inspect ?? last }
  var body: some View {
    VStack(spacing: 0) {
      HStack(spacing: 12) {
        ForEach(Pane.allCases, id: \.self) { p in
          Button {
            s.pane = p
            byteEnd = nil
          } label: {
            Text(p == .physics ? Strings.physics : p.rawValue)
              .font(.system(size: 13, weight: p == s.pane ? .semibold : .regular))
              .foregroundStyle(p == s.pane ? blue : palette.sub)
              .frame(height: 38).overlay(alignment: .bottom) {
                if p == s.pane { Rectangle().fill(blue).frame(height: 2) }
              }
          }.buttonStyle(.plain)
        }
        Spacer(minLength: 2)
        if s.pane == .console {
          Toggle("Follow", isOn: $followConsole).toggleStyle(.switch).controlSize(.small)
        } else {
          if s.pane != .physics {
            channelMenu
          }
          if s.pane == .scope || s.pane == .physics {
            Menu {
              ForEach(
                [72, 720, 7_200, 72_000, 360_000, 1_440_000, 7_200_000, 72_000_000, 216_000_000],
                id: \.self
              ) { n in
                Button(spanText(UInt64(n))) { s.span = UInt64(n) }
              }
            } label: {
              Text(spanText(s.span))
            }
            .menuStyle(.borderlessButton).frame(width: 85).help("Time window width")
          }
        }
      }.font(.system(size: 12)).padding(.horizontal, 13)
      Divider()
      if s.pane == .physics {
        PhysicsPanel(
          history: s.physics, cursor: $s.inspect, span: s.span, transfer: tape.last?.tick ?? s.ticks,
          nameWidth: 131, rowHeight: 15, trailing: 18)
      } else if s.pane == .scope {
        scope
        playback
      } else if s.pane == .bytes {
        ByteTable(s: s, end: $byteEnd)
      } else {
        console
      }
    }.onChange(of: s.filter) { _, _ in byteEnd = nil }
      .onChange(of: s.ticks) { _, n in if n == 0 { byteEnd = nil } }
  }

  private var channelMenu: some View {
    Menu {
      Button("All channels") {
        s.filter = nil
        s.inspect = nil
      }
      ForEach(Channel.allCases.filter(\.onBench)) { ch in
        Button(ch.title) {
          s.filter = ch
          s.inspect = nil
        }
      }
    } label: {
      Text(s.filter?.title ?? "All").lineLimit(1)
    }
    .menuStyle(.borderlessButton).frame(width: 110)
  }

  private func spanText(_ n: UInt64) -> String {
    if n < ticksPerMS { return "\(n/72) µs" }
    if n < 72_000_000 { return "\(n/ticksPerMS) ms" }
    return "\(n/72_000_000) s"
  }

  var playback: some View {
    HStack(spacing: 10) {
      Button {
        s.inspect = end > s.span ? end - s.span : 0
      } label: {
        Image(systemName: "chevron.left")
      }.disabled(end <= s.span).help("Previous window")
      Slider(
        value: Binding(get: { Double(end) }, set: { s.inspect = UInt64($0) }),
        in: 0...Double(max(last, 1))
      ).disabled(tape.isEmpty).controlSize(.small).accessibilityLabel(
        "End of analyzed interval")
      Button {
        s.inspect = min(last, end + s.span)
      } label: {
        Image(systemName: "chevron.right")
      }.disabled(end >= last).help("Next window")
      Text(ms(end) + " ms").monospacedDigit().foregroundStyle(palette.sub)
      Button {
        s.inspect = nil
      } label: {
        Label("Last transfer", systemImage: "arrow.right.to.line").foregroundStyle(
          s.inspect == nil ? blue : palette.sub)
      }
    }.padding(.horizontal, 14).frame(height: 31).font(.system(size: 12)).buttonStyle(.plain)
  }

  var scope: some View {
    let rec = s.recording
    let span = s.span
    let focus = s.filter
    let end = end
    let lines: [(Channel, String, Bool)] = [
      (.console, "USART1 TX", false), (.rx, "USART2 RX", false), (.tx, "USART2 TX", false),
      (.spi, "SPI2 MOSI", false), (.spi, "SPI2 MISO", true), (.drdy, "IMU · DRDY", false),
      (.left, "PE9 · Left", false), (.right, "PE11 · Right", false),
    ].filter {
      (focus == nil || $0.0 == focus)
        && (focus != nil || $0.0.rawValue <= 5 || s.snapshot?.motion != nil)
    }
    return Canvas { g, size in
      let x0 = 131.0
      let w = size.width - x0 - 18
      let row = (size.height - 24) / Double(lines.count)
      let start = end > span ? end - span : 0
      func x(_ tick: UInt64) -> Double { x0 + Double(tick - start) / Double(span) * w }
      for i in 0...5 {
        let xx = x0 + Double(i) * w / 5
        let tick = start + UInt64(i) * span / 5
        let title =
          span < ticksPerMS
          ? String(format: "%.3f µs", Double(tick) / 72)
          : String(format: "%.3f ms", Double(tick) / 72_000)
        g.label(
          title, xx, 12, 10, palette.sub, .regular,
          i == 5 ? .trailing : (i == 0 ? .leading : .center), true)
        g.seg([p(xx, 23), p(xx, size.height)], palette.line, 0.65, [3, 3])
      }
      for (i, spec) in lines.enumerated() {
        let (c, title, miso) = spec
        let y = 24 + row * (Double(i) + 0.5)
        let col = miso ? adaptive(0x087887, 0x55d3e2) : c.tint
        let events = rec.channels[c] ?? []
        let lo = events.insertionIndex(for: start)
        let hi = events.insertionIndex(for: end + 1)
        let half = min(9.0, row * 0.31)
        g.rect(14, y - 6, 3, 12, col, 1)
        g.label(title, 23, y, 12, palette.text, .medium, .leading)
        g.seg(
          [p(12, y + row / 2), p(size.width - 9, y + row / 2)], palette.line.opacity(0.65), 0.7)
        g.seg([p(x0, y + half), p(x0 + w, y + half)], palette.line, 0.7)
        if c.level {
          var value = lo == 0 ? UInt8(0) : events[lo - 1].a
          func level(_ value: UInt8) -> Double { y + (value == 0 ? half : -half) }
          var path = [p(x0, level(value))]
          for e in events[lo..<hi] {
            path += [p(x(e.tick), level(value)), p(x(e.tick), level(e.a))]
            value = e.a
          }
          path.append(p(x(end), level(value)))
          g.seg(path, col, 1.45)
        } else {
          // Densely packed bytes form one mark with a count. These
          // are transfer timestamps, not reconstructed electrical signals.
          var j = lo
          while j < hi {
            let event = events[j]
            let xx = x(event.tick)
            var next = j + 1
            while next < hi && x(events[next].tick) - xx < 1.6 { next += 1 }
            let width = (next < hi ? x(events[next].tick) : x0 + w) - xx
            let count = next - j
            let text = count > 1 ? "\(count) B" : hexByte[Int(miso ? event.b : event.a)]
            let labelWidth = Double(11 + 7 * text.count)
            g.seg([p(xx, y - half), p(xx, y + half)], col, count > 1 ? 2.5 : 1.4)
            if width > labelWidth + 3 {
              g.rect(xx + 2, y - half, labelWidth, half * 2, col.opacity(0.12), 3)
              g.label(text, xx + labelWidth / 2 + 2, y, 11, col, .semibold, .center, true)
            }
            j = next
          }
        }
        if hi > 0 {
          let e = events[hi - 1]
          let val = c.level ? String(e.a) : hexByte[Int(miso ? e.b : e.a)]
          g.label(val, x0 - 9, y, 11, col, .semibold, .trailing, true)
        }
      }
    }.accessibilityLabel("Events captured up to \(ms(end)) milliseconds")
      .help(
        "Marks show transfers. UART TX uses the end of the CPU batch, SPI2 the time inside the batch. See Bytes for complete values."
      ).clipped()
  }

  var console: some View {
    let rec = s.recording
    return ScrollViewReader { reader in
      ScrollView {
        LazyVStack(alignment: .leading, spacing: 4) {
          if rec.consoleLines.isEmpty && rec.partial.isEmpty {
            Text("Waiting for USART1 data…").foregroundStyle(palette.sub)
          }
          ForEach(0..<rec.consoleLines.count, id: \.self) { i in Text(rec.consoleLines[i]).id(i) }
          Text(rec.partial).id("tail")
        }.textSelection(.enabled).font(.system(size: 12, design: .monospaced)).frame(
          maxWidth: .infinity, alignment: .leading
        ).padding(10)
      }.onAppear { if followConsole { reader.scrollTo("tail", anchor: .bottom) } }
        .onChange(of: rec.consoleLines.count) { _, _ in
          if followConsole { reader.scrollTo("tail", anchor: .bottom) }
        }
        .onChange(of: followConsole) { _, follow in
          if follow { reader.scrollTo("tail", anchor: .bottom) }
        }
    }
  }
}

struct ByteTable: View {
  @ObservedObject var s: Session
  @Binding var end: Int?
  var body: some View {
    GeometryReader { proxy in
      let tape = s.filter.map { s.recording.channels[$0] ?? [] } ?? s.recording.all
      let rows = max(1, Int((proxy.size.height - 57) / 22))
      let total = tape.count
      let hi = min(total, end ?? total)
      let page = Array(tape[max(0, hi - rows)..<hi])
      let lo = max(0, hi - rows)
      VStack(spacing: 0) {
        row("Time (ms)", "Channel", "Data / MOSI", "MISO", "ASCII", palette.sub).background(
          palette.bar)
        ForEach(page.indices, id: \.self) { position in
          let x = page[position]
          let printable = x.a >= 32 && x.a <= 126 && x.channel != .spi
          row(
            ms(x.tick), x.channel.title, hexByte[Int(x.a)],
            x.channel == .spi ? hexByte[Int(x.b)] : "—",
            printable ? String(UnicodeScalar(x.a)) : "·", x.channel.tint)
        }
        if total == 0 { Text("Waiting for transfers…").foregroundStyle(palette.sub).padding(8) }
        Spacer(minLength: 0)
        HStack(spacing: 9) {
          Button {
            end = max(rows, hi - rows)
          } label: {
            Image(systemName: "chevron.left")
          }.disabled(lo == 0).help("Previous page")
          Slider(
            value: Binding(get: { Double(hi) }, set: { end = max(rows, Int($0)) }),
            in: 0...Double(max(total, 1))
          ).controlSize(.small).disabled(total <= rows).accessibilityLabel("Position in log")
          Button {
            end = min(hi + rows, total)
          } label: {
            Image(systemName: "chevron.right")
          }.disabled(hi == total).help("Next page")
          Text("\(hi==0 ? 0:lo+1)–\(hi) / \(total)").monospacedDigit()
          Button("Last transfer") { end = nil }.foregroundStyle(end == nil ? blue : palette.sub)
        }.buttonStyle(.plain).padding(.horizontal, 14).frame(height: 30)
      }.font(.system(size: 12))
    }
  }
  func row(_ time: String, _ ch: String, _ a: String, _ b: String, _ ascii: String, _ col: Color)
    -> some View
  {
    HStack(spacing: 2) {
      Text(time).frame(width: 123, alignment: .trailing)
      Spacer()
      Text(ch).foregroundStyle(col).frame(width: 96, alignment: .leading)
      Text(a).frame(maxWidth: .infinity)
      Text(b).frame(maxWidth: .infinity)
      Text(ascii).frame(width: 57)
    }.monospaced().padding(.horizontal, 12).frame(height: 22)
  }
}
