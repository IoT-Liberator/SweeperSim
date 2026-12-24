// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

@main
struct SweeperSimApp: App {
  @NSApplicationDelegateAdaptor(Lifecycle.self) var app
  /// Nil while the engine reads the robots, which the window needs.
  @State private var ui: RobotUI?
  /// Why the engine could not read them.
  @State private var failure: String?

  init() {
    signal(SIGPIPE, SIG_IGN)
  }

  private func shutDown() {
    ui?.run.stop()
  }

  /// The reads take seconds: they have a thread of their own.
  private func start() async {
    let process = ProcessInfo.processInfo
    let chosen = RobotCatalog.modelChoice(
      arguments: process.arguments, environment: process.environment["SWEEPERSIM_ROBOT"])
    let read = await Task.detached(priority: .userInitiated) {
      let builtIn = RobotCatalog.builtIn
      if let chosen { _ = try? RobotCatalog.robot(chosen) }
      return builtIn
    }.value
    switch read {
    case .success: ui = RobotUI()
    case .failure(let error): failure = error.localizedDescription
    }
  }

  var body: some Scene {
    Window(L.appName, id: "robot") {
      Group {
        if let ui {
          RobotWindow(ui: ui)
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
      SceneCommands(scenes: .shared, run: ui?.run)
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
