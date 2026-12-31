// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Holds off App Nap while a simulation keeps virtual time against the wall
/// clock. A napping app has every thread at idle priority as soon as its
/// window is covered, and a run in it falls to a fraction of real time.
final class Awake {
  private var activity: NSObjectProtocol?

  func hold(_ wanted: Bool) {
    if wanted, activity == nil {
      activity = ProcessInfo.processInfo.beginActivity(
        options: [.userInitiatedAllowingIdleSystemSleep, .latencyCritical],
        reason: L.speedAwakeReason)
    } else if !wanted, let held = activity {
      ProcessInfo.processInfo.endActivity(held)
      activity = nil
    }
  }

  deinit { hold(false) }
}
