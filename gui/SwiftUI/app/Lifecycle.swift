// SPDX-License-Identifier: Apache-2.0
import AppKit

/// The app quits with its window, once the run has closed its files.
final class Lifecycle: NSObject, NSApplicationDelegate {
  var run: RobotRun?
  /// Opens a file handed to the app (double click, "Open With"); those that
  /// came before there was a window wait for it.
  var opens: ((URL) -> Void)? {
    didSet {
      guard let opens else { return }
      waiting.forEach(opens)
      waiting = []
    }
  }
  private var waiting = [URL]()

  func application(_ application: NSApplication, open urls: [URL]) {
    if let opens { urls.forEach(opens) } else { waiting += urls }
  }
  /// Seconds after which the app quits though the run has not answered.
  private static let limit = 5.0

  func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }

  func applicationShouldTerminate(_ sender: NSApplication) -> NSApplication.TerminateReply {
    guard let run, run.running else {
      // What is remembered is written before the process ends.
      run?.tell("close")
      Self.leaveIfLibraryStuck()
      return .terminateNow
    }
    for window in sender.windows { window.orderOut(nil) }
    run.shutDown(within: Self.limit) {
      Self.leaveIfLibraryStuck()
      sender.reply(toApplicationShouldTerminate: true)
    }
    return .terminateLater
  }

  private static func leaveIfLibraryStuck() {
    guard let library = RobotCatalog.library else { return }
    NativeRuntime.leaveIfLibraryStuck(library: library)
  }
}
