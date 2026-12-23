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
  /// Part of the MCU bench's own recording. The bench takes no other.
  var onBench: Bool { rawValue <= 7 }
  var id: Int { rawValue }
  var title: String {
    switch self {
    case .console: return "USART1 TX"
    case .tx: return "USART2 TX"
    case .rx: return "USART2 RX"
    case .spi: return "SPI2"
    case .drdy: return "IMU · DRDY"
    case .left: return "PE9 · Left"
    case .right: return "PE11 · Right"
    case .keys: return "Panel keys"
    case .bumper: return "Bumper"
    case .uart0Tx: return "UART0 TX"
    case .uart0Rx: return "UART0 RX"
    case .scanner: return "LiDAR UART"
    }
  }
}

struct Transfer: Identifiable {
  let id: Int
  let tick: UInt64
  let channel: Channel
  let a: UInt8
  let b: UInt8
}

let hexByte = (0...255).map { String(format: "%02X", $0) }
func hex32(_ n: UInt32) -> String { String(format: "0x%08X", n) }
func ms(_ tick: UInt64) -> String { String(format: "%.6f", Double(tick) / Double(ticksPerMS)) }
func clockText(_ tick: UInt64) -> String {
  let us = tick / 72
  return String(
    format: "%02llu:%02llu.%06llu", us / 60_000_000, us / 1_000_000 % 60, us % 1_000_000)
}

extension Array where Element == Transfer {
  func insertionIndex(for tick: UInt64) -> Int {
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
  private let library: UnsafeMutableRawPointer
  typealias Write = @convention(c) (UnsafeMutableRawPointer, UnsafePointer<UInt8>, UInt32) -> Void
  private let parse: @convention(c) (UnsafePointer<UInt8>?, UInt32, UInt32, UnsafeMutableRawPointer?, UInt32) -> Int32
  let benchCreate: @convention(c) () -> OpaquePointer
  let benchFree: @convention(c) (OpaquePointer) -> Void
  let benchScan: @convention(c) (OpaquePointer, UInt32, Double, Double, UnsafeRawPointer?, UInt32, UnsafeMutableRawPointer) -> Int32
  let benchDrive: @convention(c) (OpaquePointer, UInt64, UInt32, Double, Double, Double, Double, UnsafeMutableRawPointer) -> Int32
  private let benchCSV: @convention(c) (OpaquePointer, UInt32, Write, UnsafeMutableRawPointer) -> Int32
  let signalsCall: @convention(c) (UnsafeRawPointer, UnsafeMutableRawPointer) -> Int32
  let streamCreate: @convention(c) (UInt32) -> OpaquePointer
  let streamFree: @convention(c) (OpaquePointer) -> Void
  let streamLine: @convention(c) (OpaquePointer, UnsafePointer<UInt8>?, UInt32, UnsafeMutableRawPointer) -> Int32
  let create: @convention(c) () -> OpaquePointer
  let free: @convention(c) (OpaquePointer) -> Void
  let push: @convention(c) (
    OpaquePointer, UnsafeMutableRawPointer?, UInt32, UInt32, UInt64, UInt64, UnsafeMutableRawPointer
  ) -> Int32
  let pose: @convention(c) (OpaquePointer, Double, Double) -> Int32
  private let csv: @convention(c) (UInt32, UnsafeRawPointer?, UInt32, Write, UnsafeMutableRawPointer) -> Int32
  let open: @convention(c) (UnsafePointer<CChar>, UnsafePointer<CChar>, UInt32) -> OpaquePointer?
  let handle: @convention(c) (OpaquePointer) -> Int
  let write: @convention(c) (OpaquePointer, UnsafeRawPointer?, UInt32) -> Int32
  let close: @convention(c) (OpaquePointer, UInt32) -> Int32

  static let bundled = ViewRuntime.bundled.flatMap(TraceLibrary.init)
  static func load(_ library: URL) -> TraceLibrary? {
    ViewRuntime.bundled != nil ? bundled : TraceLibrary(library)
  }

  private init?(_ url: URL) {
    guard let handle = dlopen(url.path, RTLD_LOCAL | RTLD_NOW) else { return nil }
    func symbol<T>(_ name: String) throws -> T {
      guard let p = dlsym(handle, "sweepersim_native_view_\(name)_v1") else { throw CocoaError(.executableLink) }
      return unsafeBitCast(p, to: T.self)
    }
    do {
      benchCreate = try symbol("bench_create")
      benchFree = try symbol("bench_free")
      benchScan = try symbol("bench_scan")
      benchDrive = try symbol("bench_drive")
      benchCSV = try symbol("bench_csv")
      signalsCall = try symbol("signals")
      streamCreate = try symbol("stream_create")
      streamFree = try symbol("stream_free")
      streamLine = try symbol("stream_line")
      parse = try symbol("events")
      create = try symbol("trace_create")
      free = try symbol("trace_free")
      push = try symbol("trace_push")
      pose = try symbol("trace_pose")
      csv = try symbol("trace_csv")
      open = try symbol("archive_open")
      self.handle = try symbol("archive_handle")
      write = try symbol("archive_write")
      close = try symbol("archive_close")
    } catch { dlclose(handle); return nil }
    self.library = handle
  }
  deinit { dlclose(library) }

  func events(_ line: String, kind: UInt32 = 0) -> [Row]? {
    var utf8 = line
    return utf8.withUTF8 { bytes in
      // Even [0,0,0,0] takes nine bytes on the wire.
      let capacity = bytes.count / 9
      var rows = [Row](repeating: Row(), count: capacity)
      let n = rows.withUnsafeMutableBytes {
        parse(bytes.baseAddress, UInt32(bytes.count), kind, $0.baseAddress, UInt32(capacity))
      }
      guard n >= 0 && n <= capacity else { return nil }
      rows.removeLast(capacity - Int(n))
      return rows
    }
  }

  private struct Motion {
    var tick, ms: UInt64
    var left, right: Int32
    var values: (Double, Double, Double, Double, Double, Double, Double, Double, Double, Double, Double)
    init(_ r: MotionReport) {
      tick = r.tick; ms = r.ms
      left = r.wheels[0]; right = r.wheels[1]
      func value(_ i: Int) -> Double { r.values[i] ?? .nan }
      values = (value(0),value(1),value(2),value(3),value(4),value(5),value(6),value(7),value(8),value(9),value(10))
    }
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
    try render { write, destination in benchCSV(bench, 0, write, destination) }
  }
  func transfersCSV(_ rows: [Transfer]) throws -> String {
    try export(0,rows.map { Row(tick: $0.tick, channel: UInt64($0.channel.rawValue), a: UInt64($0.a), b: UInt64($0.b)) })
  }
  func motionCSV(_ rows: [MotionReport]) throws -> String {
    try export(2, rows.map(Motion.init))
  }
}

/// One recording per reset. Display caches mirror the Rust-provided interval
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

  var sensorEvents = [SensorState.Event]()
  var driveSamples = [(tick: UInt64, duty: Double, speed: Double)]()
  let scan: ScanHistory
  private(set) var reports = [MotionReport]()
  private(set) var path = [CGPoint]()
  func appendMotion(_ motion: MotionState) {
    reports.append(contentsOf: motion.reports)
    let x = motion.pose[0], y = motion.pose[1]
    if let trace, api?.pose(trace, x, y) == 1 { path.append(CGPoint(x: x, y: y)) }
  }
  private(set) var all = [Transfer]()
  private(set) var channels = [Channel: [Transfer]]()
  private(set) var consoleLines = [String]()
  private(set) var partial = ""
  private(set) var total = 0
  var limit: Int?
  var wide = false
  func count(_ c: Channel) -> Int { channels[c]?.count ?? 0 }
  func append(_ delta: [[UInt64]]) {
    append(rows: delta.compactMap { e in
      e.count == 4 ? TraceLibrary.Row(tick: e[0], channel: e[1], a: e[2], b: e[3]) : nil
    })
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
    if let oldest = all.first, oldest.id < first {
      all.removeFirst(min(first - oldest.id, all.count))
      for (channel,list) in channels {
        channels[channel] = Array(list.drop(while: { $0.id < first }))
      }
    }
    for id in max(first,start)..<total {
      let e = batch[id - start]
      let row = Transfer(id: id, tick: e.tick, channel: Channel(rawValue: Int(e.channel))!,
                         a: UInt8(truncatingIfNeeded: e.a), b: UInt8(truncatingIfNeeded: e.b))
      all.append(row)
      channels[row.channel, default: []].append(row)
    }
    let bytes = UnsafeBufferPointer(start: span.console, count: Int(span.bytes))
    let text = String(decoding: bytes, as: UTF8.self)
    let lines = text.split(separator: "\n", omittingEmptySubsequences: false)
    consoleLines.append(contentsOf: lines.dropLast().map(String.init))
    partial = String(lines.last ?? "")
  }
}

/// A single background reader owns the archive after the engine borrows its
/// telemetry fd. Swift passes raw chunks to Rust before GUI line framing.
final class TraceArchive: @unchecked Sendable {
  let api: TraceLibrary
  let url: URL
  private var archive: OpaquePointer?

  init(api: TraceLibrary, recordings: URL, recording runtime: NativeRuntime? = nil) throws {
    // A link the user chose is followed here; the engine refuses one swapped in later.
    let root = recordings.standardizedFileURL.resolvingSymlinksInPath()
    let stem = "linux-\(UUID().uuidString)"
    let paired = runtime?.canRecordTelemetry == true
    guard let a = api.open(root.path, stem, paired ? 1 : 0) else { throw CocoaError(.fileWriteUnknown) }
    do {
      if let runtime, paired { try runtime.recordTelemetry(descriptor: Int32(api.handle(a))) }
    } catch {
      _ = api.close(a,1)
      throw error
    }
    self.api = api
    url = root.appendingPathComponent("\(stem).stdout")
    archive = a
  }
  func write(contentsOf data: Data) throws {
    guard let archive, data.withUnsafeBytes({ api.write(archive, $0.baseAddress, UInt32($0.count)) }) == 0
    else { throw CocoaError(.fileWriteUnknown) }
  }
  func close() throws {
    guard let a = archive else { return }
    archive = nil
    guard api.close(a,0) == 0 else { throw CocoaError(.fileWriteUnknown) }
  }
  deinit { try? close() }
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
