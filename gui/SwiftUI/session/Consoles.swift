// SPDX-License-Identifier: Apache-2.0

/// What a console has beyond the lines already had, as `sweepersim_app_read_v1`
/// gives it.
struct ConsoleNews: Decodable {
  /// Lines that have ended since the start of the run.
  let total: Int
  /// Those after the lines had that are still kept.
  let lines: [String]
  /// The line that has not ended, a prompt for one.
  let waiting: String?
}

/// What a console panel shows: the newest lines, the one that waits for its
/// end last.
struct ShownConsole {
  private static let limit = 512
  private(set) var lines = [String]()
  /// How many lines there have been, the waiting one included.
  private(set) var total = 0
  /// How many of the run's lines have been taken.
  private(set) var ended = 0
  private var waits = false

  /// Whether `news` changes what is shown.
  func differs(from news: ConsoleNews) -> Bool {
    let waiting = news.waiting.flatMap { $0.isEmpty ? nil : $0 }
    return news.total != ended || waiting != (waits ? lines.last : nil)
  }

  mutating func take(_ news: ConsoleNews) {
    if waits {
      lines.removeLast()
      total -= 1
    }
    lines += news.lines
    total += news.total - ended
    ended = news.total
    waits = news.waiting?.isEmpty == false
    if waits, let waiting = news.waiting {
      lines.append(waiting)
      total += 1
    }
    trim()
  }

  /// A line of the app's own, such as why a run did not start.
  mutating func note(_ line: String) {
    lines.insert(line, at: lines.count - (waits ? 1 : 0))
    total += 1
    trim()
  }

  private mutating func trim() {
    if lines.count > Self.limit { lines.removeFirst(lines.count - Self.limit) }
  }
}
