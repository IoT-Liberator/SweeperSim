// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// The text field of the Linux console tells the menu that typing is going on,
/// so that Space types a space instead of pausing the simulation.
struct TextEntryActiveKey: FocusedValueKey { typealias Value = Bool }
extension FocusedValues {
  var textEntryActive: Bool? {
    get { self[TextEntryActiveKey.self] }
    set { self[TextEntryActiveKey.self] = newValue }
  }
}

/// Every toolbar command exists here too, with the same shortcut, plus the
/// view switching and the analyzer's domain toggles.
struct RobotCommands: Commands {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun
  @ObservedObject var analyzer: AnalyzerState
  @FocusedValue(\.textEntryActive) private var typing

  init(ui: RobotUI) {
    self.ui = ui
    run = ui.run
    analyzer = ui.analyzer
  }

  private enum L {
    static let showMCU = String(localized: "Show MCU Channels")
    static let showLinux = String(localized: "Show Linux Channels")
    static let showInspector = String(localized: "Show Inspector")
    static let hideInspector = String(localized: "Hide Inspector")
  }

  var body: some Commands {
    CommandMenu(Strings.simulation) {
      Button(ui.pauseTitle, action: ui.togglePause)
        .keyboardShortcut(.space, modifiers: [])
        .disabled(typing == true)
      Button(Strings.stop, action: ui.stop)
        .keyboardShortcut(".", modifiers: .command)
        .disabled(!run.running)
      Button(run.isBench ? Strings.step : Strings.step1Instruction, action: ui.stepBench)
        .keyboardShortcut(.rightArrow, modifiers: .command)
        .disabled(!ui.canStepBench)
      if run.isBench { BenchStepMenuItems(ui: ui) }
      Button(Strings.reset, action: run.resetBench)
        .keyboardShortcut("r", modifiers: .command)
        .disabled(!ui.canResetBench)
      Menu(Strings.speed) { SpeedMenuItems(run: run) }
      Divider()
      Button("\(Strings.sessionSettings)…") { ui.showSettings = true }
    }
    CommandGroup(after: .toolbar) {
      Divider()
      Button(Strings.simulation) { ui.screen = .simulation }
        .keyboardShortcut("1", modifiers: .command)
      Button(Strings.mcuFocus) { ui.screen = .mcuFocus }
        .keyboardShortcut("2", modifiers: .command)
        .disabled(!run.hasBoard)
      Button(Strings.mechanics) { ui.screen = .mechanics }
        .keyboardShortcut("3", modifiers: .command)
      Divider()
      Button(ui.inspectorShown ? L.hideInspector : L.showInspector) {
        ui.inspectorShown.toggle()
      }
      .keyboardShortcut("0", modifiers: [.command, .option])
      .disabled(ui.screen != .simulation)
      Toggle(L.showMCU, isOn: $analyzer.showMCU)
        .keyboardShortcut("m", modifiers: [.command, .option])
      Toggle(L.showLinux, isOn: $analyzer.showLinux)
        .keyboardShortcut("l", modifiers: [.command, .option])
    }
  }
}

/// File ▸ Open Scene… (⌘O) and File ▸ Scene, the list of scenes with the one
/// in use checked: those configured into the bundle and those opened before.
/// The specification has no scene choice; this is the smallest addition,
/// where macOS opens documents. The scene stays fixed while a robot run uses
/// it.
struct SceneCommands: Commands {
  @ObservedObject var scenes: SceneLibrary
  @ObservedObject var run: LinuxRun

  private enum L {
    static let remove = String(localized: "Remove from List")
  }

  private var choice: Binding<URL?> {
    Binding(get: { scenes.current }, set: { if let url = $0 { scenes.select(url) } })
  }

  var body: some Commands {
    CommandGroup(after: .newItem) {
      Button(Strings.openScene) { scenes.chooseFile() }
        .keyboardShortcut("o", modifiers: .command)
        .disabled(run.running)
      Menu(Strings.sceneMenu) {
        Picker(Strings.sceneMenu, selection: choice) {
          ForEach(scenes.entries) { entry in
            Text(entry.title).tag(Optional(entry.url))
          }
        }
        .pickerStyle(.inline)
        .labelsHidden()
        if let current = scenes.current,
          scenes.entries.contains(where: { $0.url == current && !$0.configured })
        {
          Divider()
          Button(L.remove) { scenes.remove(current) }
        }
      }
      .disabled(run.running || scenes.entries.isEmpty)
    }
  }
}

/// The standard About panel, with the line about the IoT-Liberator family.
enum AboutPanel {
  static let repository = URL(string: "https://github.com/IoT-Liberator/SweeperSim")!

  @MainActor static func show() {
    let style = NSMutableParagraphStyle()
    style.alignment = .center
    let base: [NSAttributedString.Key: Any] = [
      .font: NSFont.systemFont(ofSize: NSFont.smallSystemFontSize),
      .foregroundColor: NSColor.labelColor,
      .paragraphStyle: style,
    ]
    let credits = NSMutableAttributedString(
      string: String(localized: "SweeperSim is part of the IoT-Liberator family.") + "\n",
      attributes: base)
    var linkAttributes = base
    linkAttributes[.link] = repository
    credits.append(
      NSAttributedString(string: "github.com/IoT-Liberator/SweeperSim", attributes: linkAttributes))
    NSApp.orderFrontStandardAboutPanel(options: [
      .applicationName: Strings.appName,
      .credits: credits,
    ])
  }
}
