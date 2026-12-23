// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

@main
struct SweeperSimApp: App {
  @NSApplicationDelegateAdaptor(Lifecycle.self) var app
  @StateObject private var ui: RobotUI

  init() {
    signal(SIGPIPE, SIG_IGN)
    _ui = StateObject(wrappedValue: RobotUI())
  }

  private func shutDown() {
    ui.run.stop()
  }

  var body: some Scene {
    Window(Strings.robotName, id: "robot") {
      RobotWindow(ui: ui)
        .onDisappear { shutDown() }
        .onReceive(
          NotificationCenter.default.publisher(for: NSApplication.willTerminateNotification)
        ) { _ in shutDown() }
    }
    .commandsRemoved()
    .windowToolbarStyle(.unified)
    .defaultSize(width: 1440, height: 900)
    .commands {
      CommandGroup(replacing: .newItem) {}
      SceneCommands(scenes: ui.scenes, run: ui.run)
      CommandGroup(replacing: .appInfo) {
        Button(String(localized: "About \(Strings.appName)")) { AboutPanel.show() }
      }
      RobotCommands(ui: ui)
    }
  }
}

final class Lifecycle: NSObject, NSApplicationDelegate {
  func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}
