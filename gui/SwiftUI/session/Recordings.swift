// SPDX-License-Identifier: Apache-2.0
import AppKit

struct RecordingExists: LocalizedError {
  let file: URL
  var errorDescription: String? { L.errorRecordingExists(file: file.path) }
}

/// Lets the save panel take no file that a new recording would not be made in:
/// the telemetry file and, beside it, the run's events.
final class NewRecordingOnly: NSObject, NSOpenSavePanelDelegate {
  /// `x.tlm` has `x.jsonl` beside it, any other name gets `.jsonl` added.
  static func events(beside telemetry: URL) -> URL {
    telemetry.pathExtension == "tlm"
      ? telemetry.deletingPathExtension().appendingPathExtension("jsonl")
      : telemetry.appendingPathExtension("jsonl")
  }

  func panel(_ sender: Any, validate url: URL) throws {
    for file in [url, Self.events(beside: url)]
    where (try? FileManager.default.attributesOfItem(atPath: file.path)) != nil {
      throw RecordingExists(file: file)
    }
  }
}

/// Where runs are recorded: `SWEEPERSIM_RECORDINGS_DIR`, then the
/// `RecordingsDirectory` user default, then the same key of the bundle, then
/// `recordings` in the application's Application Support folder.
enum Recordings {
  static func directory(
    environment: [String: String] = ProcessInfo.processInfo.environment,
    defaults: UserDefaults = .standard, bundle: Bundle = .main
  ) throws -> URL {
    let chosen = [
      environment["SWEEPERSIM_RECORDINGS_DIR"], defaults.string(forKey: "RecordingsDirectory"),
      bundle.object(forInfoDictionaryKey: "RecordingsDirectory") as? String,
    ].compactMap { $0 }.first { !$0.isEmpty }
    if let chosen {
      return URL(fileURLWithPath: (chosen as NSString).expandingTildeInPath, isDirectory: true)
    }
    return try appFolder(bundle: bundle).appendingPathComponent("recordings", isDirectory: true)
  }

  /// The app's own folder in Application Support.
  static func appFolder(bundle: Bundle = .main) throws -> URL {
    let support = try FileManager.default.url(
      for: .applicationSupportDirectory, in: .userDomainMask, appropriateFor: nil, create: true)
    return support.appendingPathComponent(bundle.bundleIdentifier ?? "SweeperSim", isDirectory: true)
  }
}
