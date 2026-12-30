// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// A scrolling, selectable log that follows the newest line until the user
/// scrolls up, and follows again when they scroll back to the end.
struct ConsoleLog: View {
  let lines: [String]
  /// The number of lines ever received; the first shown line is `revision - lines.count`.
  let revision: Int
  let placeholder: String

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
          Text(verbatim: line).id(index)
        }
      }
      .textSelection(.enabled)
      .font(.system(.subheadline, design: .monospaced))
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
      PanelHeader(title: run.linuxConsoleTitle, symbol: "terminal", symbolTint: Theme.linuxDomain) {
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
        placeholder: placeholder)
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
      PanelHeader(title: run.mcuConsoleTitle, symbol: "cpu", symbolTint: Theme.mcuDomain) {
        Text(L.panelConsoleCount(n: run.mcuLogRevision))
      }
      .padding(.horizontal, 10).frame(height: 30)
      ConsoleLog(
        lines: run.mcuLog, revision: run.mcuLogRevision,
        placeholder: run.hasBoard ? (run.running ? L.consoleWaiting : L.consoleEmpty) : L.sensorValueNoSignal)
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
