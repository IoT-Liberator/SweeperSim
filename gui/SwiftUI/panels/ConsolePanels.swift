// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// The two consoles of the bottom dock: Linux UART0 with its command field,
/// and STM32 USART1, which is read-only. Both take the window's light or dark
/// appearance; the line colours are the dark variants in light mode.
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
          Label(L.consoleFollow, systemImage: "arrow.down.to.line")
        }
        .buttonStyle(.borderedProminent).controlSize(.small).padding(8)
      }
    }
  }
}

struct LinuxConsolePanel: View {
  let run: RobotRun
  @State private var input = ""
  @FocusState private var typing: Bool

  private var canSend: Bool { run.consoleTakesInput && !run.isBench && run.running && !run.paused }
  /// The bench has a Linux console in the layout, and nothing behind it.
  private var title: String {
    run.hasLinux || run.isBench || run.hasBoard ? L.panelLinuxConsole : L.panelFirmwareConsole
  }

  /// What the console says before the first line.
  private var placeholder: String {
    if run.isBench { return L.mcuNotSimulatedCpu }
    if run.hasLinux { return run.running ? L.consoleStarting : L.consoleEmpty }
    if run.hasBoard { return L.sensorValueNoSignal }
    return run.running ? L.consoleFirmwareSilent : L.consoleEmpty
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
            .buttonStyle(.borderless).help("\(L.consoleShowLog)\n\(url.path)")
            .accessibilityLabel(Text(L.consoleShowLog))
          }
          if run.isBench {
            Text(L.statusNotSimulated)
          } else {
            Text(L.panelConsoleCount(n: run.logRevision))
          }
        }
      }
      .padding(.horizontal, 10).frame(height: 30)
      ConsoleLog(
        lines: run.log, revision: run.logRevision,
        placeholder: placeholder, color: LineColors.linux)
      // A console that takes nothing has no field to type into.
      if run.consoleTakesInput || run.isBench {
        HStack(spacing: 8) {
          TextField(L.consoleCommand, text: $input)
            .textFieldStyle(.roundedBorder).focused($typing)
            .onSubmit(send)
          Button(L.consoleSend, action: send).disabled(input.isEmpty)
        }
        .padding(8).disabled(!canSend)
        .help(canSend ? "" : run.isBench ? L.mcuNotSimulatedCpu : L.consoleCannotSend)
      }
    }
    .focusedSceneValue(\.textEntryActive, typing)
  }
}

struct McuConsolePanel: View {
  let run: RobotRun

  var body: some View {
    VStack(spacing: 0) {
      PanelHeader(title: run.hasBoard ? L.panelMcuConsole : L.termMcu, symbol: "cpu", symbolTint: Theme.mcuDomain) {
        Text(L.panelConsoleCount(n: run.mcuLogRevision))
      }
      .padding(.horizontal, 10).frame(height: 30)
      ConsoleLog(
        lines: run.mcuLog, revision: run.mcuLogRevision,
        placeholder: run.hasBoard ? (run.running ? L.consoleWaiting : L.consoleEmpty) : L.sensorValueNoSignal, color: LineColors.mcu)
      // The MCU's port, which only its console has.
      if run.motorController {
        HStack(spacing: 6) {
          Image(systemName: "lock")
          Text(run.board["console"].map { L.panelReadonly(port: $0) } ?? L.mcuNodeReadonly)
          Spacer()
        }
        .font(.callout).foregroundStyle(.secondary)
        .padding(.horizontal, 10).frame(height: 44)
      }
    }
  }
}
