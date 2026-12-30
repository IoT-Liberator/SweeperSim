// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The electrical record of a recording, as the view library gives it:
/// SweeperSimViewElectricalV1 of view.h.
struct Electrical {
  static let size = 168
  var bytes = [UInt64](repeating: 0, count: Electrical.size / 8)
  /// Bit 3: the recording has ended and all of it is in.
  var available: UInt32 { bytes.withUnsafeBytes { $0.loadUnaligned(fromByteOffset: 20, as: UInt32.self) } }
}

/// One non-simulation view per session. The main actor owns both the handle
/// and all of its buffers. The archive and live readers keep their own cursors.
@MainActor final class NativeView {
  private typealias Create = @convention(c) () -> OpaquePointer?
  private typealias Free = @convention(c) (OpaquePointer) -> Void
  private typealias Command = @convention(c) (OpaquePointer) -> Int32
  private typealias Read = @convention(c) (OpaquePointer, UnsafeMutableRawPointer) -> Int32
  private typealias Push = @convention(c) (OpaquePointer, UnsafeRawPointer, UInt32, UInt64) -> Int32
  private typealias Cursor = @convention(c) (OpaquePointer, UInt64, UnsafeMutableRawPointer) -> Int32
  private typealias History = @convention(c) (
    OpaquePointer, UInt64, UInt64, UnsafeMutableRawPointer, UInt32) -> Int32
  private typealias Observe3D = @convention(c) (
    OpaquePointer, Double, Double, Double, Double, Double, Double, Double) -> Int32
  private typealias Sweeps = @convention(c) (
    OpaquePointer, UInt64, UInt32, UInt64, UnsafeMutableRawPointer?, UInt32, UnsafeMutableRawPointer) -> Int32

  struct Stats {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), count: UInt32 = 0, model: UInt32 = 0
    var firstTick: UInt64 = 0, lastTick: UInt64 = 0, dropped: UInt64 = 0, sequence: UInt64 = 0
    var mainSeconds = 0.0, sideSeconds = 0.0
  }

  struct Sweep {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), tick: UInt64 = 0
    var ax: Float = 0, ay: Float = 0, az: Float = 0
    var bx: Float = 0, by: Float = 0, bz: Float = 0
    /// Six places of three floats; the first `blades` are where the side
    /// brush's blades end.
    var tips: (Float, Float, Float, Float, Float, Float, Float, Float, Float,
               Float, Float, Float, Float, Float, Float, Float, Float, Float)
      = (0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    var blades: UInt32 = 0, join: UInt32 = 0
    var a: SIMD3<Double> { SIMD3(Double(ax), Double(ay), Double(az)) }
    var b: SIMD3<Double> { SIMD3(Double(bx), Double(by), Double(bz)) }
    func tip(_ blade: Int) -> SIMD3<Double> {
      withUnsafeBytes(of: tips) { bytes in
        let at = bytes.bindMemory(to: Float.self)
        return SIMD3(Double(at[3 * blade]), Double(at[3 * blade + 1]), Double(at[3 * blade + 2]))
      }
    }
  }

  struct SweepRange {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var revision: UInt64 = 0, first: UInt64 = 0, end: UInt64 = 0
  }

  private let view: OpaquePointer
  private let free: Free
  private let reset: Command
  private let push: Push
  private let history: History
  private let cursor: Cursor
  private let stats: Read
  private let observe3D: Observe3D?
  private let sweeps: Sweeps?
  private let brushTime: Cursor?
  private typealias Feed = @convention(c) (OpaquePointer, UnsafeRawPointer, UInt32) -> Int32
  private let telemetry: Feed?
  private let electricalRead: Read?

  init?(library engine: URL, packaged: URL? = ViewRuntime.bundled) {
    let url = packaged ?? engine
    guard let lib = AppLibrary.handle(url) else { return nil }
    func symbol<T>(_ name: String, _ type: T.Type) -> T? {
      dlsym(lib, "sweepersim_native_view_" + name + "_v1").map { unsafeBitCast($0, to: T.self) }
    }
    guard let create = symbol("create", Create.self), let free = symbol("free", Free.self),
          let reset = symbol("reset", Command.self), let push = symbol("push", Push.self),
          let history = symbol("history", History.self), let cursor = symbol("cursor", Cursor.self),
          let stats = symbol("stats", Read.self), let handle = create()
    else { return nil }
    self.view = handle
    self.free = free
    self.reset = reset
    self.push = push
    self.history = history
    self.cursor = cursor
    self.stats = stats
    observe3D = symbol("observe_3d", Observe3D.self)
    sweeps = symbol("sweeps", Sweeps.self)
    brushTime = symbol("brush_time", Cursor.self)
    telemetry = symbol("telemetry", Feed.self)
    electricalRead = symbol("electrical", Read.self)
  }

  /// The next bytes of a recording's telemetry file.
  func feed(telemetry bytes: Data) -> Bool {
    guard let telemetry else { return false }
    return bytes.withUnsafeBytes { telemetry(view, $0.baseAddress!, UInt32($0.count)) } == 0
  }

  func electrical() -> Electrical? {
    guard let electricalRead else { return nil }
    var record = Electrical()
    return record.bytes.withUnsafeMutableBytes { raw in
      raw.storeBytes(of: UInt32(Electrical.size), toByteOffset: 4, as: UInt32.self)
      return electricalRead(view, raw.baseAddress!) == 0
    } ? record : nil
  }

  deinit {
    free(view)
  }

  private(set) var summary = Stats()
  private(set) var oldest: PhysicsV1?
  private(set) var latest: PhysicsV1?

  func clear() {
    _ = reset(view)
    summary = Stats()
    oldest = nil
    latest = nil
  }

  func append(_ batch: [PhysicsV1], count: Int, dropped: UInt64) -> Bool {
    var next = Stats()
    guard count > 0, count <= batch.count,
          push(view, batch, UInt32(count), dropped) >= 0,
          stats(view, &next) >= 0, next.abi == 1, next.size == MemoryLayout<Stats>.stride,
          next.count > 0, next.count <= PhysicsHistory.capacity,
          let first = row(at: next.firstTick), let last = row(at: .max)
    else { return false }
    summary = next
    oldest = first
    latest = last
    return true
  }

  func row(at tick: UInt64) -> PhysicsV1? {
    var value = PhysicsV1()
    return cursor(view, tick, &value) == 1 ? value : nil
  }

  func samples(from first: UInt64, through last: UInt64) -> [PhysicsV1] {
    guard summary.count > 0, first <= last else { return [] }
    if first == last {
      guard let exact = row(at: first), exact.ticks == first else { return [] }
      return [exact]
    }
    // Always request the full range. The analyzer needs every sample.
    return Array(unsafeUninitializedCapacity: Int(summary.count)) { buffer, initialized in
      let out = buffer.baseAddress!
      out.initialize(to: PhysicsV1())
      let n = history(view, first, last, out, summary.count)
      initialized = n > 0 && n <= summary.count ? Int(n) : 0
    }
  }

  var hasBrushes: Bool { observe3D != nil && sweeps != nil && brushTime != nil }
  func observe(_ sample: BrushTruth) {
    _ = observe3D?(view, Double(sample.ticks) / 72_000_000, sample.x, sample.y, sample.yaw,
                   sample.floorZ + sample.z, sample.roll, sample.pitch)
  }
  /// How long the main and the side brush motor had been driven.
  func brushSeconds(at tick: UInt64) -> SIMD2<Double> {
    var value = SIMD2<Double>()
    return brushTime?(view, tick, &value) == 1 ? value : SIMD2(summary.mainSeconds, summary.sideSeconds)
  }
  func readSweeps(through tick: UInt64, side: Int, after offset: UInt64,
                  into buffer: inout [Sweep], range: inout SweepRange) -> Int {
    guard let sweeps, !buffer.isEmpty else { return -1 }
    buffer[0] = Sweep()
    range = SweepRange()
    let capacity = UInt32(buffer.count)
    return Int(sweeps(view, tick, UInt32(side), offset, &buffer, capacity, &range))
  }
}
