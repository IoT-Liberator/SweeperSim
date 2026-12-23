// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// The MCU bench with pins, registers and the chassis drawing. The robot
/// window is the default; `--banc`, or `SWEEPERSIM_LAYOUT=banc` in the bundle's
/// environment, opens the bench instead.
let benchLayout =
  CommandLine.arguments.contains("--banc")
  || ProcessInfo.processInfo.environment["SWEEPERSIM_LAYOUT"] == "banc"

@main
struct SweeperSimApp: App {
  @NSApplicationDelegateAdaptor(Lifecycle.self) var app
  @StateObject private var ui: RobotUI

  init() {
    signal(SIGPIPE, SIG_IGN)
    let runtime = Bundle.main.bundleURL.appendingPathComponent(
      "Contents/Frameworks/libsweepersim_engine.dylib")
    let firmware = URL(fileURLWithPath: Bundle.main.object(forInfoDictionaryKey: "FirmwareReference") as? String ?? "")
    let session = Session(runtime: runtime, firmware: firmware)
    _ui = StateObject(wrappedValue: RobotUI(session: session))
  }

  private func shutDown() {
    ui.session.linux.stop()
    ui.session.shutdown()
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
    .defaultLaunchBehavior(benchLayout ? .suppressed : .presented)
    .commands {
      CommandGroup(replacing: .newItem) {}
      // The scene for the robot window and the bench alike.
      SceneCommands(scenes: ui.scenes, run: ui.session.linux)
      CommandGroup(replacing: .appInfo) {
        Button(String(localized: "About \(Strings.appName)")) { AboutPanel.show() }
      }
      if !benchLayout { RobotCommands(ui: ui) }
    }

    Window("S50 MCU bench", id: "bench") {
      BenchScreen(s: ui.session)
        .frame(minWidth: 1080, minHeight: 705)
        // Opened from the session screen, closing it ends the bench alone.
        .onDisappear { if benchLayout { shutDown() } else { ui.session.closeBench() } }
        .onReceive(
          NotificationCenter.default.publisher(for: NSApplication.willTerminateNotification)
        ) { _ in shutDown() }
    }
    .windowStyle(.hiddenTitleBar).defaultSize(width: 1470, height: 940)
    .commandsRemoved()
    .defaultLaunchBehavior(benchLayout ? .presented : .suppressed)
  }
}

final class Lifecycle: NSObject, NSApplicationDelegate {
  func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }
}
