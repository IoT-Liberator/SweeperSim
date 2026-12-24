// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

@main
struct SweeperSimApp: App {
  @NSApplicationDelegateAdaptor(Lifecycle.self) var app
  /// Nil while the engine reads the robots, which the window needs.
  @State private var ui: RobotUI?

  init() {
    signal(SIGPIPE, SIG_IGN)
  }

  private func shutDown() {
    ui?.run.stop()
  }

  /// The read takes a second: it has a thread of its own.
  private func start() async {
    _ = await Task.detached(priority: .userInitiated) { _ = RobotCatalog.builtIn }.value
    ui = RobotUI()
  }

  var body: some Scene {
    Window(L.appName, id: "robot") {
      Group {
        if let ui {
          RobotWindow(ui: ui)
        } else {
          ProgressView().frame(minWidth: 1100, minHeight: 700).task { await start() }
        }
      }
      .onDisappear { shutDown() }
      .onReceive(
        NotificationCenter.default.publisher(for: NSApplication.willTerminateNotification)
      ) { _ in shutDown() }
    }
    .windowToolbarStyle(.unified)
    .defaultSize(width: 1440, height: 900)
    .commands {
      CommandGroup(replacing: .newItem) {}
      // There is one window and closing it quits, so the Window menu has no
      // entry that would open it.
      CommandGroup(replacing: .singleWindowList) {}
      if let ui { SceneCommands(scenes: ui.scenes, run: ui.run) }
      CommandGroup(replacing: .appInfo) {
        Button(L.aboutItem(app: L.appName)) { AboutPanel.show() }
      }
      if let ui { RobotCommands(ui: ui) }
    }
  }
}

final class Lifecycle: NSObject, NSApplicationDelegate {
  func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}
