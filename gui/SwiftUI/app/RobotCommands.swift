// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// What takes keys that commands have: the Linux console's text field, the form
/// with the bench's place and the app's settings. The menu leaves them the keys,
/// so that Space types a space instead of pausing the simulation.
struct TextEntryActiveKey: FocusedValueKey { typealias Value = Bool }
struct PoseFormOpenKey: FocusedValueKey { typealias Value = Bool }
struct AppSettingsFrontKey: FocusedValueKey { typealias Value = Bool }
extension FocusedValues {
  var textEntryActive: Bool? {
    get { self[TextEntryActiveKey.self] }
    set { self[TextEntryActiveKey.self] = newValue }
  }
  var poseFormOpen: Bool? {
    get { self[PoseFormOpenKey.self] }
    set { self[PoseFormOpenKey.self] = newValue }
  }
  var appSettingsFront: Bool? {
    get { self[AppSettingsFrontKey.self] }
    set { self[AppSettingsFrontKey.self] = newValue }
  }
}

/// Every toolbar command exists here too, with the same shortcut, plus the
/// view switching and the analyzer's domain toggles.
struct RobotCommands: Commands {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject var analyzer: AnalyzerState
  @FocusedValue(\.textEntryActive) private var typing
  @FocusedValue(\.poseFormOpen) private var placing
  @FocusedValue(\.appSettingsFront) private var inAppSettings
  @Environment(\.openWindow) private var openWindow

  init(ui: RobotUI) {
    self.ui = ui
    run = ui.run
    analyzer = ui.analyzer
  }

  /// Something on screen uses Space and the arrow keys itself.
  private var keysTaken: Bool {
    typing == true || placing == true || inAppSettings == true || ui.showSettings
  }

  var body: some Commands {
    CommandMenu(L.screenSimulation) {
      Button(ui.pauseTitle, action: ui.togglePause)
        .keyboardShortcut(AppCommand.runPause.shortcut)
        .disabled(keysTaken)
      Button(L.cmdStop, action: ui.stop)
        .keyboardShortcut(AppCommand.stop.shortcut)
        .disabled(!run.running)
      Button(L.cmdStep, action: ui.step)
        .keyboardShortcut(AppCommand.step.shortcut)
        .disabled(!ui.canStep || keysTaken)
      if run.isBench { BenchStepMenuItems(ui: ui) }
      Button(L.cmdReset, action: run.reset)
        .keyboardShortcut(AppCommand.reset.shortcut)
        .disabled(!run.canReset)
      Menu(L.cmdSpeed) { SpeedMenuItems(run: run) }
      // The bench has no panel keys to press.
      if !run.isBench {
        Divider()
        ForEach(run.panelKeys, id: \.id) { key in
          Button(key.title) { run.sendRobotKey(key.key) }
            .keyboardShortcut(key.command.shortcut)
            .disabled(!run.running || run.paused)
        }
      }
      if !run.removableParts.isEmpty {
        Divider()
        ForEach(run.removableParts) { part in
          Toggle(part.title, isOn: Binding(get: { run.isFitted(part) }, set: { run.fit(part, $0) }))
            .disabled(!run.canFit(part))
        }
      }
      Divider()
      Button(L.menuSessionSettings) { ui.showSettings = true }
        .keyboardShortcut(AppCommand.sessionSettings.shortcut)
    }
    CommandGroup(replacing: .importExport) {
      Menu(L.latestExport) { ExportButtons(run: ui.run) }
    }
    CommandGroup(after: .toolbar) {
      Divider()
      ForEach(RobotScreen.allCases) { screen in
        Button(screen.title) { ui.screen = screen }
          .keyboardShortcut(screen.command.shortcut)
          .disabled(!RobotScreen.offered(mcuViews: run.motorController).contains(screen))
      }
      Divider()
      Menu(L.layerGroup) { LayerToggles(ui: ui, run: run) }
      Menu(L.mapFloor) { MapMenuItems(ui: ui, run: run) }
      Divider()
      Button(ui.columnShown ? L.menuHideInspector : L.menuShowInspector) {
        ui.columnShown.toggle()
      }
      .keyboardShortcut(AppCommand.robotColumn.shortcut)
      .disabled(ui.screen == .mcuFocus)
      Button(L.menuInspectorWindow) {
        ui.detailsPage = "motors"
        openWindow(id: DetailsWindow.id)
      }
        .keyboardShortcut(AppCommand.inspector.shortcut)
      Button(L.menuAnalyzerWindow) { openWindow(id: AnalyzerWindow.id) }
        .keyboardShortcut(AppCommand.analyzerWindow.shortcut)
        .disabled(!run.hasAnalyzer)
      Toggle(L.menuShowMcuChannels, isOn: $analyzer.showMCU)
        .disabled(!run.motorController)
      Toggle(L.menuShowLinuxChannels, isOn: $analyzer.showLinux)
        .disabled(!run.motorController)
      Divider()
      Button(L.menuZoomIn) { ui.zoom(AppCommand.zoomIn) }
        .keyboardShortcut(AppCommand.zoomIn.shortcut)
        .disabled(!ui.zooms)
      Button(L.menuZoomOut) { ui.zoom(AppCommand.zoomOut) }
        .keyboardShortcut(AppCommand.zoomOut.shortcut)
        .disabled(!ui.zooms)
      Button(L.menuZoomFit) { ui.zoom(AppCommand.zoomFit) }
        .keyboardShortcut(AppCommand.zoomFit.shortcut)
        .disabled(!ui.zooms)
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
        .keyboardShortcut(AppCommand.openScene.shortcut)
        .disabled(fixed)
      Menu(L.menuOpenRecent) {
        ForEach(scenes.recent, id: \.self) { url in
          Button(url.lastPathComponent) { scenes.openRecent(url) }
        }
        Divider()
        Button(L.menuClearRecent) { scenes.clearRecent() }
      }
      .disabled(fixed || scenes.recent.isEmpty)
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
    openOutside(page)
  }
}

/// Open `url` with the program the system has for it; why it cannot be is said.
@MainActor private func openOutside(_ url: URL) {
  NSWorkspace.shared.open(url, configuration: NSWorkspace.OpenConfiguration()) { _, error in
    guard let error else { return }
    Task { @MainActor in _ = NSAlert(error: error).runModal() }
  }
}

/// Help ▸ Getting started, in the person's browser. The menu has it from the
/// start, before the robots are read.
struct HelpCommands: Commands {
  var body: some Commands {
    CommandGroup(replacing: .help) {
      Button(L.menuGuide) {
        guard let guide = LibraryWords.bundled?.shell()?.guide, let url = URL(string: guide) else { return }
        openOutside(url)
      }
    }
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
    // The licences of what the app is built from, a file of the bundle.
    if let notices = Bundle.main.resourceURL?.appendingPathComponent("Licenses/THIRD-PARTY-NOTICES.txt") {
      linkAttributes[.link] = notices
      credits.append(NSAttributedString(string: "\n", attributes: base))
      credits.append(NSAttributedString(string: L.aboutNotices, attributes: linkAttributes))
    }
    NSApp.orderFrontStandardAboutPanel(options: [
      .applicationName: L.appName,
      .credits: credits,
      NSApplication.AboutPanelOptionKey(rawValue: "Copyright"): L.aboutCopyrightLine,
    ])
  }
}
