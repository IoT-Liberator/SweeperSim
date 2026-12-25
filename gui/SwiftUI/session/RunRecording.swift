// SPDX-License-Identifier: Apache-2.0
import Darwin
import Foundation

/// The files the engine records a run into: the lines the command line writes
/// (`.jsonl`) and the telemetry (`.tlm`). The app only makes them; the engine
/// writes through its own copies of the descriptors.
struct RunRecording {
  let events: URL
  let telemetry: URL
  private(set) var eventsDescriptor: Int32
  private(set) var telemetryDescriptor: Int32

  init(in recordings: URL) throws {
    // A link the user chose is followed here; a file is never opened through one.
    let root = recordings.standardizedFileURL.resolvingSymlinksInPath()
    try FileManager.default.createDirectory(
      at: root, withIntermediateDirectories: true, attributes: [.posixPermissions: 0o700])
    let stem = "linux-\(UUID().uuidString)"
    events = root.appendingPathComponent("\(stem).jsonl")
    telemetry = root.appendingPathComponent("\(stem).tlm")
    func exclusive(_ url: URL) throws -> Int32 {
      let descriptor = Darwin.open(url.path, O_WRONLY | O_CREAT | O_EXCL | O_NOFOLLOW | O_CLOEXEC, 0o600)
      guard descriptor >= 0 else { throw POSIXError(POSIXErrorCode(rawValue: errno) ?? .EIO) }
      return descriptor
    }
    eventsDescriptor = try exclusive(events)
    do { telemetryDescriptor = try exclusive(telemetry) } catch {
      Darwin.close(eventsDescriptor)
      try? FileManager.default.removeItem(at: events)
      throw error
    }
  }

  /// The engine has taken its copies.
  mutating func close() {
    for descriptor in [eventsDescriptor, telemetryDescriptor] where descriptor >= 0 { Darwin.close(descriptor) }
    (eventsDescriptor, telemetryDescriptor) = (-1, -1)
  }

  /// No run was opened on them.
  mutating func discard() {
    close()
    try? FileManager.default.removeItem(at: events)
    try? FileManager.default.removeItem(at: telemetry)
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
    let support = try FileManager.default.url(
      for: .applicationSupportDirectory, in: .userDomainMask, appropriateFor: nil, create: true)
    return support
      .appendingPathComponent(bundle.bundleIdentifier ?? "SweeperSim", isDirectory: true)
      .appendingPathComponent("recordings", isDirectory: true)
  }
}
