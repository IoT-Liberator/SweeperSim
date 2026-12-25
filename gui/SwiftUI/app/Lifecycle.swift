// SPDX-License-Identifier: Apache-2.0
import AppKit

/// The app quits with its window, once the run has closed its files.
final class Lifecycle: NSObject, NSApplicationDelegate {
  var run: LinuxRun?
  /// Seconds after which the app quits though the run has not answered.
  private static let limit = 5.0

  func applicationShouldTerminateAfterLastWindowClosed(_ sender: NSApplication) -> Bool { true }

  func applicationShouldTerminate(_ sender: NSApplication) -> NSApplication.TerminateReply {
    guard let run, run.running else { return .terminateNow }
    for window in sender.windows { window.orderOut(nil) }
    run.shutDown(within: Self.limit) { sender.reply(toApplicationShouldTerminate: true) }
    return .terminateLater
  }
}
