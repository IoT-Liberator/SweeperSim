// SPDX-License-Identifier: Apache-2.0
import Foundation

enum Channel: Int, CaseIterable, Identifiable {
  case console = 1
  case tx, rx, spi, drdy, left, right
  /// The panel keys, a mask that is nonzero while any is pressed (trace
  /// channel 8 of the MCU).
  case keys, bumper
  /// The Linux side's serial lines, in the engine's `LINUX_EVENTS` (trace
  /// channels 10 to 12): the console as the guest wrote it, what the
  /// observer typed to it, and the scanner's bytes to the guest in bursts
  /// (`a` the first byte, `b` the count).
  case uart0Tx = 10, uart0Rx, scanner
  var level: Bool { self == .drdy || self == .left || self == .right || self == .keys || self == .bumper }
  /// One transfer stands for `b` bytes starting with `a`.
  var burst: Bool { self == .scanner }
  var id: Int { rawValue }
}

struct Transfer: Identifiable {
  /// Its place among those of its channel, and the channel: its identity in a
  /// list.
  let id: Int
  let tick: UInt64
  let channel: Channel
  let a: UInt8
  let b: UInt8
}

let hexByte = (0...255).map { String(format: "%02X", $0) }

/// Writes off the main thread, which a slow disk would hold; the sentence of a
/// failure.
func writeCSV(_ csv: String, to url: URL) async -> String? {
  await Task.detached(priority: .userInitiated) {
    do {
      try csv.write(to: url, atomically: true, encoding: .utf8)
      return nil
    } catch { return L.errorCsv(detail: error.localizedDescription) }
  }.value
}
