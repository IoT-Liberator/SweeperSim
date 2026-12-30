// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// The map windows show the run of the main window and close with it.
private struct ClosesMapWindows: ViewModifier {
  @Environment(\.dismissWindow) private var dismissWindow

  func body(content: Content) -> some View {
    content.onDisappear {
      dismissWindow(id: MapWindowID.map)
      dismissWindow(id: MapWindowID.scope)
      dismissWindow(id: DetailsWindow.id)
    }
  }
}

@main
struct SweeperSimApp: App {
  @NSApplicationDelegateAdaptor(Lifecycle.self) var app
  /// Nil while the engine reads the robots, which the window needs.
  @State private var ui: RobotUI?
  /// Why the engine could not read them.
  @State private var failure: String?

  @AppStorage(Appearance.key) private var appearance = Appearance.system

  init() {
    signal(SIGPIPE, SIG_IGN)
  }

  /// The reads take seconds: they have a thread of their own.
  private func start() async {
    let process = ProcessInfo.processInfo
    let chosen = RobotCatalog.modelChoice(
      arguments: process.arguments, environment: process.environment["SWEEPERSIM_ROBOT"])
    let lastFile = LastSession.file
    let read = await Task.detached(priority: .userInitiated) {
      let records = RobotRecord.read
      var last: LastSession?
      if case .success = records {
        if let chosen { _ = try? RobotCatalog.robot(chosen) }
        // What the command line chose is not replaced.
        if chosen == nil { last = LastSession.read(from: lastFile) }
      }
      return (records, last)
    }.value
    switch read.0 {
    case .success:
      let made = RobotUI()
      made.restore(read.1, from: lastFile)
      app.run = made.run
      ui = made
      // A scene double-clicked wins over the remembered one.
      app.opens = { made.open($0) }
    case .failure(let error): failure = error.localizedDescription
    }
  }

  var body: some Scene {
    Window(L.appName, id: "robot") {
      Group {
        if let ui {
          RobotWindow(ui: ui).modifier(ClosesMapWindows())
        } else if let failure {
          ContentUnavailableView {
            Label(L.errorRobotDescription, systemImage: "exclamationmark.triangle")
          } description: {
            Text(failure)
          }
          .frame(minWidth: 1100, minHeight: 700)
        } else {
          ProgressView().frame(minWidth: 1100, minHeight: 700).task { await start() }
        }
      }
      .onAppear { appearance.apply() }
      // The window may close while another panel keeps the app running.
      .onDisappear { ui?.run.stop() }
    }
    .windowToolbarStyle(.unified)
    .defaultSize(width: 1440, height: 900)
    .commands {
      CommandGroup(replacing: .newItem) {}
      // There is one window and closing it quits, so the Window menu has no
      // entry that would open it.
      CommandGroup(replacing: .singleWindowList) {}
      SceneCommands(scenes: .shared, run: ui?.run)
      CommandGroup(replacing: .appInfo) {
        Button(L.aboutItem(app: L.appName)) { AboutPanel.show() }
      }
      if let ui { RobotCommands(ui: ui) }
      HelpCommands()
    }
    Settings { AppSettingsView() }
    further(L.mapWindow, id: MapWindowID.map, width: 760, height: 610) { MapWindow(ui: $0) }
    further(L.mapScope, id: MapWindowID.scope, width: 760, height: 610) { ScopeWindow(ui: $0) }
    further(L.inspectorTitle, id: DetailsWindow.id, width: 560, height: 640) { DetailsWindow(ui: $0) }
    further(L.analyzerWindowTitle, id: AnalyzerWindow.id, width: 900, height: 560) { AnalyzerWindow(ui: $0) }
  }

  /// A further window, open only when asked for.
  private func further<Content: View>(
    _ title: String, id: String, width: Double, height: Double, @ViewBuilder content: @escaping (RobotUI) -> Content
  ) -> some Scene {
    Window(title, id: id) {
      if let ui { content(ui) }
    }
    .defaultSize(width: width, height: height)
    .defaultLaunchBehavior(.suppressed)
    .restorationBehavior(.disabled)
    .commandsRemoved()
  }
}
