// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The electrical channels of the run's recording, followed piece by piece
/// off the main thread.
@MainActor final class PowerFollower {
  private let library: URL?
  private var file: URL?
  private var view: NativeView?
  private var offset: UInt64 = 0
  private var reading = false
  private(set) var latest = Electrical()
  /// The file is no telemetry stream; nothing more of it is read.
  private(set) var broken = false

  init(library: URL? = ViewRuntime.bundled) { self.library = library }

  func follow(_ recording: URL) {
    if recording != file {
      file = recording
      view = library.flatMap { NativeView(library: $0, packaged: $0) }
      (offset, reading, latest, broken) = (0, false, Electrical(), false)
    }
    // Bit 3: the recording has ended and all of it is in.
    guard !reading, !broken, latest.available & 8 == 0 else { return }
    reading = true
    let from = offset
    Task {
      let piece = await Task.detached(priority: .utility) { () -> Data in
        guard let handle = try? FileHandle(forReadingFrom: recording) else { return Data() }
        defer { try? handle.close() }
        try? handle.seek(toOffset: from)
        return (try? handle.read(upToCount: 524_288)) ?? Data()
      }.value
      guard recording == file else { return }
      reading = false
      guard !piece.isEmpty else { return }
      guard view?.feed(telemetry: piece) == true else {
        broken = true
        return
      }
      offset += UInt64(piece.count)
      latest = view?.electrical() ?? latest
    }
  }
}
