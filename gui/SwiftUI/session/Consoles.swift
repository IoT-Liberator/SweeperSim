// SPDX-License-Identifier: Apache-2.0
// The lines of the two consoles: the Linux console and the MCU's service
// terminal.
import Foundation

/// The newest lines of one console, at most as many as the window keeps.
struct ConsoleWindow: Sendable {
  static let limit = 512
  private var storage = [String]()
  private(set) var total = 0

  mutating func append(_ line: String) {
    if storage.count < Self.limit {
      storage.append(line)
    } else {
      storage[total % Self.limit] = line
    }
    total += 1
  }

  /// In order of time.
  var lines: [String] {
    guard total > Self.limit else { return storage }
    let start = total % Self.limit
    return Array(storage[start...]) + storage[..<start]
  }
}

/// What a console panel shows: the newest lines, the one that waits for its
/// end last.
struct ShownConsole {
  private(set) var lines = [String]()
  /// How many lines there have been, the waiting one included.
  private(set) var total = 0
  private var waits = false

  /// Add `ended` lines, the newest of `count`; `waiting` is the unfinished
  /// line after them, empty for none and nil for the one there was.
  mutating func append(_ ended: [String], of count: Int? = nil, waiting: String? = nil) {
    guard !ended.isEmpty || waiting != nil else { return }
    var kept: String?
    if waits {
      kept = lines.removeLast()
      total -= 1
    }
    // Lines that ended took the waiting one with them.
    let last = waiting ?? (ended.isEmpty ? kept : nil)
    waits = last?.isEmpty == false
    lines += ended
    total += count ?? ended.count
    if waits, let last {
      lines.append(last)
      total += 1
    }
    if lines.count > ConsoleWindow.limit { lines.removeFirst(lines.count - ConsoleWindow.limit) }
  }
}

/// The MCU's service terminal as an MCU alone sends it, byte by byte.
struct ByteTerminal {
  /// The characters after which the line goes on in the next one, as in
  /// `gui/shared/src/consoles.rs`.
  private static let longest = 200
  private var bytes = [UInt8]()

  /// The line that has not ended.
  var waiting: String {
    var line = bytes[...]
    while line.last == 13 || line.last == 10 { line = line.dropLast() }
    return String(decoding: line, as: UTF8.self)
  }

  mutating func take(_ byte: UInt8, into ended: inout ConsoleWindow) {
    // Neither a line's end nor the rest of a character starts a line.
    let starts = byte != 10 && byte != 13 && byte & 0xC0 != 0x80
    if starts && bytes.count >= Self.longest {
      ended.append(waiting)
      bytes = []
    }
    bytes.append(byte)
    if byte == 10 {
      ended.append(waiting)
      bytes = []
    }
  }
}
