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
  let run: RobotRun
  @ObservedObject var analyzer: AnalyzerState
  @FocusedValue(\.textEntryActive) private var typing
  @Environment(\.openWindow) private var openWindow

  init(ui: RobotUI) {
    self.ui = ui
    run = ui.run
    analyzer = ui.analyzer
  }

  var body: some Commands {
    CommandMenu(L.screenSimulation) {
      Button(ui.pauseTitle, action: ui.togglePause)
        .keyboardShortcut(.space, modifiers: [])
        .disabled(typing == true)
      Button(L.cmdStop, action: ui.stop)
        .keyboardShortcut(".", modifiers: .command)
        .disabled(!run.running)
      Button(L.cmdStep, action: ui.step)
        .keyboardShortcut(.rightArrow, modifiers: .command)
        .disabled(!ui.canStep)
      if run.isBench { BenchStepMenuItems(ui: ui) }
      Button(L.cmdReset, action: run.reset)
        .keyboardShortcut("r", modifiers: .command)
        .disabled(!run.canReset)
      Menu(L.cmdSpeed) { SpeedMenuItems(run: run) }
      if !run.removableParts.isEmpty {
        Divider()
        ForEach(run.removableParts) { part in
          Toggle(part.title, isOn: Binding(get: { run.isFitted(part) }, set: { run.fit(part, $0) }))
            .disabled(!run.canFit(part))
        }
      }
      Divider()
      Button(L.menuSessionSettings) { ui.showSettings = true }
    }
    CommandGroup(replacing: .importExport) {
      Menu(L.latestExport) { ExportButtons(run: ui.run) }
    }
    CommandGroup(after: .toolbar) {
      Divider()
      ForEach(RobotScreen.allCases) { screen in
        Button(screen.title) { ui.screen = screen }
          .keyboardShortcut(KeyEquivalent(screen.shortcut), modifiers: .command)
          .disabled(!RobotScreen.offered(mcuViews: run.hasMCUViews).contains(screen))
      }
      Divider()
      Menu(L.layerGroup) { LayerToggles(ui: ui, run: run) }
      Menu(L.mapFloor) { MapMenuItems(ui: ui, run: run) }
      Divider()
      Button(ui.inspectorShown ? L.menuHideInspector : L.menuShowInspector) {
        ui.inspectorShown.toggle()
      }
      .keyboardShortcut("0", modifiers: [.command, .option])
      .disabled(ui.screen == .mcuFocus)
      Button(L.menuInspectorWindow) { openWindow(id: InspectorWindow.id) }
        .keyboardShortcut("i", modifiers: [.command, .shift])
      Toggle(L.menuShowMcuChannels, isOn: $analyzer.showMCU)
        .keyboardShortcut("m", modifiers: [.command, .option])
        .disabled(!run.motorController)
      Toggle(L.menuShowLinuxChannels, isOn: $analyzer.showLinux)
        .keyboardShortcut("l", modifiers: [.command, .option])
        .disabled(!run.motorController)
    }
  }
}

/// File ▸ Open Scene… (⌘O) and File ▸ Scene, the list of scenes with the one
/// in use checked: those configured into the bundle and those opened before.
/// They sit where macOS opens documents. The scene stays fixed while a robot
/// run uses it.
struct SceneCommands: Commands {
  @ObservedObject var scenes: SceneLibrary
  /// Nil while the app is still reading the robots. The items are there all the
  /// same: a menu that starts empty is not shown later either.
  let run: RobotRun?
  private var fixed: Bool { run?.running != false }

  private var choice: Binding<URL?> {
    Binding(get: { scenes.current }, set: { if let url = $0 { scenes.select(url) } })
  }

  var body: some Commands {
    CommandGroup(after: .newItem) {
      Button(L.menuOpenScene) { scenes.chooseFile() }
        .keyboardShortcut("o", modifiers: .command)
        .disabled(fixed)
      Menu(L.menuScene) {
        Picker(L.menuScene, selection: choice) {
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
          Button(L.menuRemoveFromList) { scenes.remove(current) }
        }
      }
      .disabled(fixed || scenes.entries.isEmpty)
      Divider()
      Button(L.menuViewer) { RecordingViewer.open() }
    }
  }
}

/// The page that shows a recording, in the person's browser.
enum RecordingViewer {
  @MainActor static func open() {
    guard let page = Bundle.main.url(forResource: "telemetry-view", withExtension: "html", subdirectory: "Viewer")
    else {
      let alert = NSAlert()
      alert.messageText = L.errorIncompleteApp
      alert.runModal()
      return
    }
    NSWorkspace.shared.open(page)
  }
}

/// The standard About panel, with the licence, the robots and the line about the
/// IoT-Liberator family.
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
    let robots = RobotChoice.all.map(\.title).joined(separator: ", ")
    let credits = NSMutableAttributedString(
      string: [L.aboutLicense, "\(L.aboutRobots): \(robots)", L.aboutFamily(app: L.appName)]
        .joined(separator: "\n") + "\n",
      attributes: base)
    var linkAttributes = base
    linkAttributes[.link] = repository
    credits.append(
      NSAttributedString(string: "github.com/IoT-Liberator/SweeperSim", attributes: linkAttributes))
    NSApp.orderFrontStandardAboutPanel(options: [
      .applicationName: L.appName,
      .credits: credits,
      NSApplication.AboutPanelOptionKey(rawValue: "Copyright"): L.aboutCopyrightLine,
    ])
  }
}
