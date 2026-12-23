// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// The two consoles of the bottom dock: Linux UART0 with its command field,
/// and STM32 USART1, which is read-only. Both take the window's light or dark
/// appearance; the line colours are the dark variants in light mode.
private enum L {
  static let linuxTitle = String(localized: "Linux UART0")
  static let mcuTitle = String(localized: "STM32 USART1")
  static let command = String(localized: "UART0 command")
  static let send = String(localized: "Send")
  static let readOnly = String(localized: "USART1 · read-only")
  static let linuxEmpty = String(localized: "No output yet. Run the simulation to see the Linux console.")
  static let linuxWaiting = String(localized: "Starting Linux…")
  static let mcuEmpty = String(localized: "No output yet. Run the simulation to see the MCU console.")
  static let mcuWaiting = String(localized: "Waiting for USART1 output…")
  static let followOutput = String(localized: "Follow output")
  static let archive = String(localized: "Show the complete stdout/stderr archive in Finder")
  static let cannotSend = String(localized: "The command field works while a Linux run is going and not paused.")
  static let noLinux = String(localized: "Not simulated: the MCU bench runs without Linux.")
  static func lines(_ prefix: String, _ n: Int) -> String {
    String(localized: "\(prefix) · \(n) lines")
  }
}

private enum LineColors {
  static let warning = adaptive(0xB45309, 0xFFB568)
  static let good = adaptive(0x0E7A35, 0x6FE8B8)
  static let bus = adaptive(0x0E6F8A, 0x5FD8FF)
  static let info = adaptive(0x1B5FB8, 0x8CD9FF)
  static let led = adaptive(0x7A5B00, 0xE6D980)

  static func linux(_ line: String) -> Color {
    if line.localizedCaseInsensitiveContains("fail") || line.contains("R16_ERROR")
      || line.hasPrefix("MCU_RESET")
    { return warning }
    if line.hasPrefix("R16_OK") || line.hasPrefix("MCU_VERSION_OK")
      || line.contains("RoboController started")
    { return good }
    if line.hasPrefix("UART2") || line.hasPrefix("LDS_") { return bus }
    return .primary
  }

  static func mcu(_ line: String) -> Color {
    if line.localizedCaseInsensitiveContains("error") || line.localizedCaseInsensitiveContains("fail") {
      return warning
    }
    if line.hasPrefix("OK") || line.hasPrefix("VERSION") { return good }
    if line.hasPrefix("LED_PWM") { return led }
    return info
  }
}

/// A scrolling, selectable log that follows the newest line until the user
/// scrolls up, and follows again when they scroll back to the end.
struct ConsoleLog: View {
  let lines: [String]
  /// The number of lines ever received; the first shown line is `revision - lines.count`.
  let revision: Int
  let placeholder: String
  let color: (String) -> Color

  @State private var position = ScrollPosition(edge: .bottom)
  @State private var follow = true
  @State private var userScrolling = false

  var body: some View {
    ScrollView {
      LazyVStack(alignment: .leading, spacing: 3) {
        if lines.isEmpty {
          Text(placeholder).foregroundStyle(.secondary)
        }
        let first = revision - lines.count
        ForEach(first..<revision, id: \.self) { index in
          let line = lines[index - first]
          Text(verbatim: line).foregroundStyle(color(line)).id(index)
        }
      }
      .textSelection(.enabled)
      .font(.system(size: 11, design: .monospaced))
      .frame(maxWidth: .infinity, alignment: .leading)
      .padding(8)
    }
    .scrollPosition($position)
    .background(Theme.wellBackground)
    .onChange(of: revision) { if follow { position.scrollTo(edge: .bottom) } }
    .onScrollPhaseChange { _, phase in
      userScrolling = phase == .tracking || phase == .interacting || phase == .decelerating
    }
    .onScrollGeometryChange(for: Bool.self) { geometry in
      geometry.contentOffset.y + geometry.containerSize.height >= geometry.contentSize.height - 8
    } action: { _, atEnd in
      if userScrolling { follow = atEnd }
    }
    .overlay(alignment: .bottomTrailing) {
      if !follow {
        Button {
          follow = true
          position.scrollTo(edge: .bottom)
        } label: {
          Label(L.followOutput, systemImage: "arrow.down.to.line")
        }
        .buttonStyle(.borderedProminent).controlSize(.small).padding(8)
      }
    }
  }
}

struct LinuxConsolePanel: View {
  @ObservedObject var run: LinuxRun
  @State private var input = ""
  @FocusState private var typing: Bool

  private var canSend: Bool { run.hasBoard && !run.isBench && run.running && !run.paused }
  /// The bench has a Linux console in the layout, and nothing behind it.
  private var title: String {
    run.hasLinux || run.isBench ? L.linuxTitle : (run.hasBoard ? "AP UART0" : "SIL")
  }

  private func send() {
    guard canSend, !input.isEmpty else { return }
    run.sendUART0(input)
    input = ""
  }

  var body: some View {
    VStack(spacing: 0) {
      PanelHeader(title: title, symbol: "terminal", symbolTint: Theme.linuxDomain) {
        HStack(spacing: 8) {
          if let url = run.rawOutputURL {
            Button {
              NSWorkspace.shared.activateFileViewerSelecting([url])
            } label: {
              Image(systemName: "doc.text")
            }
            .buttonStyle(.borderless).help("\(L.archive)\n\(url.path)")
            .accessibilityLabel(Text(L.archive))
          }
          if run.isBench {
            Text(Strings.notSimulated)
          } else {
            Text(L.lines(run.hasBoard ? "R16" : "AP", run.logRevision))
          }
        }
      }
      .padding(.horizontal, 10).frame(height: 30)
      ConsoleLog(
        lines: run.log, revision: run.logRevision,
        placeholder: run.isBench ? L.noLinux : run.hasLinux ? (run.running ? L.linuxWaiting : L.linuxEmpty) : Strings.noSignal, color: LineColors.linux)
      HStack(spacing: 8) {
        TextField(L.command, text: $input)
          .textFieldStyle(.roundedBorder).focused($typing)
          .onSubmit(send)
        Button(L.send, action: send).disabled(input.isEmpty)
      }
      .padding(8).disabled(!canSend)
      .help(canSend ? "" : run.isBench ? L.noLinux : L.cannotSend)
    }
    .focusedSceneValue(\.textEntryActive, typing)
  }
}

struct McuConsolePanel: View {
  @ObservedObject var run: LinuxRun

  var body: some View {
    VStack(spacing: 0) {
      PanelHeader(title: run.hasBoard ? L.mcuTitle : Strings.mcu, symbol: "cpu", symbolTint: Theme.mcuDomain) {
        Text(L.lines("MCU", run.mcuLogRevision))
      }
      .padding(.horizontal, 10).frame(height: 30)
      ConsoleLog(
        lines: run.mcuLog, revision: run.mcuLogRevision,
        placeholder: run.hasBoard ? (run.running ? L.mcuWaiting : L.mcuEmpty) : Strings.noSignal, color: LineColors.mcu)
      HStack(spacing: 6) {
        Image(systemName: "lock")
        Text(L.readOnly)
        Spacer()
      }
      .font(.callout).foregroundStyle(.secondary)
      .padding(.horizontal, 10).frame(height: 44)
    }
  }
}
