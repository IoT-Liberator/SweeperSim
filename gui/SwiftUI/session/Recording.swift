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
  let id: Int
  let tick: UInt64
  let channel: Channel
  let a: UInt8
  let b: UInt8
}

let hexByte = (0...255).map { String(format: "%02X", $0) }

extension Transfer {
  /// The lists of several channels as one, in the order the run told them.
  static func inOrder(_ lists: [ArraySlice<Transfer>]) -> [Transfer] {
    lists.flatMap { $0 }.sorted { $0.id < $1.id }
  }
}

extension Array where Element == Transfer {
  fileprivate func insertionIndex(for tick: UInt64) -> Int {
    var lo = 0
    var hi = count
    while lo < hi {
      let m = (lo + hi) / 2
      if self[m].tick < tick { lo = m + 1 } else { hi = m }
    }
    return lo
  }
}

/// The recording ABI comes from the same package as the rest of the Rust view.
/// A session can load a different simulation runtime. Standalone tools name the
/// view library explicitly. Only immutable function pointers cross threads.
final class TraceLibrary: @unchecked Sendable {
  struct Row: Equatable, Sendable {
    var tick: UInt64 = 0, channel: UInt64 = 0, a: UInt64 = 0, b: UInt64 = 0
  }
  struct Span {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var first: UInt64 = 0, end: UInt64 = 0
    var console: UnsafePointer<UInt8>?
    var bytes: UInt64 = 0
  }
  typealias Write = @convention(c) (UnsafeMutableRawPointer, UnsafePointer<UInt8>, UInt32) -> Void
  let benchCreate: @convention(c) () -> OpaquePointer
  let benchFree: @convention(c) (OpaquePointer) -> Void
  let benchScan: @convention(c) (OpaquePointer, UInt32, Double, Double, UnsafeRawPointer?, UInt32, UnsafeMutableRawPointer) -> Int32
  private let benchCSV: @convention(c) (OpaquePointer, Write, UnsafeMutableRawPointer) -> Int32
  let create: @convention(c) () -> OpaquePointer
  let free: @convention(c) (OpaquePointer) -> Void
  let push: @convention(c) (
    OpaquePointer, UnsafeMutableRawPointer?, UInt32, UInt32, UInt64, UInt64, UnsafeMutableRawPointer
  ) -> Int32
  private let csv: @convention(c) (UInt32, UnsafeRawPointer?, UInt32, Write, UnsafeMutableRawPointer) -> Int32

  static let bundled = ViewRuntime.bundled.flatMap(TraceLibrary.init)
  static func load(_ library: URL) -> TraceLibrary? {
    ViewRuntime.bundled != nil ? bundled : TraceLibrary(library)
  }

  private init?(_ url: URL) {
    guard let handle = AppLibrary.handle(url) else { return nil }
    func symbol<T>(_ name: String) throws -> T {
      guard let p = dlsym(handle, "sweepersim_native_view_\(name)_v1") else { throw CocoaError(.executableLink) }
      return unsafeBitCast(p, to: T.self)
    }
    do {
      benchCreate = try symbol("bench_create")
      benchFree = try symbol("bench_free")
      benchScan = try symbol("bench_scan")
      benchCSV = try symbol("bench_csv")
      create = try symbol("trace_create")
      free = try symbol("trace_free")
      push = try symbol("trace_push")
      csv = try symbol("trace_csv")
    } catch { return nil }
  }

  private func render(_ publish: (Write, UnsafeMutableRawPointer) -> Int32) throws -> String {
    var text = ""
    let status = withUnsafeMutablePointer(to: &text) { destination in
      publish({ context, ptr, length in
        let chunk = UnsafeBufferPointer(start: ptr, count: Int(length))
        context.assumingMemoryBound(to: String.self).pointee += String(decoding: chunk, as: UTF8.self)
      }, UnsafeMutableRawPointer(destination))
    }
    guard status == 0 else { throw CocoaError(.fileWriteUnknown) }
    return text
  }
  private func export<T>(_ format: UInt32, _ rows: [T]) throws -> String {
    try render { write, destination in
      rows.withUnsafeBytes { bytes in
        csv(format, bytes.baseAddress, UInt32(rows.count), write, destination)
      }
    }
  }
  func raysCSV(_ bench: OpaquePointer) throws -> String {
    try render { write, destination in benchCSV(bench, write, destination) }
  }
  /// The transfers in the order of their ticks. A span of `gaps` is a row of
  /// no channel, with the tick at which recording began again.
  func transfersCSV(_ rows: [Transfer], gaps: TraceGaps = TraceGaps()) throws -> String {
    var spans = gaps.gaps.map { Row(tick: $0.from, channel: 0, a: $0.to ?? 0, b: 0) }[...]
    var all = [Row]()
    for row in rows {
      while let span = spans.first, span.tick <= row.tick { all.append(spans.removeFirst()) }
      all.append(Row(tick: row.tick, channel: UInt64(row.channel.rawValue), a: UInt64(row.a), b: UInt64(row.b)))
    }
    return try export(0, all + spans)
  }
}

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

/// The transfers of one run. Display caches mirror the Rust-provided interval
/// by ordinal, including simultaneous events on a single pin.
final class Recording {
  let api: TraceLibrary?
  private let trace: OpaquePointer?
  init(api: TraceLibrary? = TraceLibrary.bundled) {
    self.api = api
    trace = api?.create()
    scan = ScanHistory(api: api)
  }
  deinit { if let trace { api?.free(trace) } }

  let scan: ScanHistory
  private var channels = [Channel: [Transfer]]()
  /// The ordinal below which the transfers are no longer held.
  private var dropped = 0
  private(set) var total = 0
  /// Bytes and edges of each channel since the start, the dropped ones too.
  private(set) var counted = [Channel: Int]()
  var limit: Int?
  var wide = false
  func count(_ c: Channel) -> Int { channels[c]?.count ?? 0 }
  /// The newest `limit` transfers of a channel up to a tick, and how many of
  /// those held there are up to it.
  func transfers(_ channel: Channel, upTo tick: UInt64, limit: Int) -> (rows: ArraySlice<Transfer>, upto: Int) {
    let list = channels[channel] ?? []
    let upto = tick == .max ? list.count : list.insertionIndex(for: tick + 1)
    return (list[max(0, upto - limit)..<upto], upto)
  }
  /// The tick of the newest transfer, 0 with none.
  var newestTick: UInt64 {
    Channel.allCases.compactMap { transfers($0, upTo: .max, limit: 1).rows.last?.tick }.max() ?? 0
  }
  func append(rows: [TraceLibrary.Row]) {
    guard let api, let trace else { return }
    var batch = rows, span = TraceLibrary.Span()
    let maximum = UInt64(limit ?? 0)
    let count = batch.withUnsafeMutableBytes {
      api.push(trace, $0.baseAddress, UInt32(rows.count), wide ? 0x1ffe : 0xfe,
               maximum, maximum / 2, &span)
    }
    precondition(count >= 0 && span.abi == 1)
    total = Int(span.end)
    let first = Int(span.first), start = total - Int(count)
    if first > dropped {
      dropped = first
      for (channel,list) in channels {
        channels[channel] = Array(list.drop(while: { $0.id < first }))
      }
    }
    for id in max(first,start)..<total {
      let e = batch[id - start]
      let row = Transfer(id: id, tick: e.tick, channel: Channel(rawValue: Int(e.channel))!,
                         a: UInt8(truncatingIfNeeded: e.a), b: UInt8(truncatingIfNeeded: e.b))
      channels[row.channel, default: []].append(row)
      // The scanner's bytes are told a burst at a time.
      counted[row.channel, default: 0] += row.channel.burst ? Int(row.b) : 1
    }
  }
}
