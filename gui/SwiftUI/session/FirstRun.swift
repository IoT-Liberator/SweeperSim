// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the scene says before the app has run a simulation: what to press.
enum FirstRun {
  /// The user default that a run sets, for good.
  static let key = "HasRun"

  /// Nil once the app has run, while it runs, and for a robot without a key
  /// that starts cleaning.
  static func hint(used: Bool, running: Bool, keys: [PanelKey]) -> String? {
    guard !used, !running, let start = keys.first(where: { $0.id == "start" }) else { return nil }
    return L.sceneFirstRun(key: start.key)
  }
}
