// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The reading functions of view.h over the physics view of the run, which the
/// session owns: it is borrowed anew for every call, and nothing is read while
/// there is none. The main actor owns the buffers.
@MainActor final class NativeView {
  private typealias Read = @convention(c) (OpaquePointer, UnsafeMutableRawPointer) -> Int32
  private typealias Cursor = @convention(c) (OpaquePointer, UInt64, UnsafeMutableRawPointer) -> Int32
  private typealias History = @convention(c) (
    OpaquePointer, UInt64, UInt64, UnsafeMutableRawPointer, UInt32) -> Int32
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

  private let borrow: () -> OpaquePointer?
  private let history: History
  private let cursor: Cursor
  private let stats: Read
  private let sweeps: Sweeps
  private let brushTime: Cursor

  init?(library engine: URL, borrow: @escaping () -> OpaquePointer?) {
    guard let lib = AppLibrary.handle(ViewRuntime.bundled ?? engine) else { return nil }
    func symbol<T>(_ name: String, _ type: T.Type) -> T? {
      dlsym(lib, "sweepersim_native_view_" + name + "_v1").map { unsafeBitCast($0, to: T.self) }
    }
    guard let history = symbol("history", History.self), let cursor = symbol("cursor", Cursor.self),
          let stats = symbol("stats", Read.self), let sweeps = symbol("sweeps", Sweeps.self),
          let brushTime = symbol("brush_time", Cursor.self)
    else { return nil }
    self.borrow = borrow
    (self.history, self.cursor, self.stats, self.sweeps, self.brushTime) = (history, cursor, stats, sweeps, brushTime)
  }

  private(set) var summary = Stats()
  private(set) var oldest: PhysicsV1?
  private(set) var latest: PhysicsV1?

  /// Read how much the view holds, and its ends; whether that has changed.
  func refresh() -> Bool {
    var next = Stats()
    guard let view = borrow(), stats(view, &next) >= 0, next.abi == 1,
          next.size == MemoryLayout<Stats>.stride, next.count <= PhysicsHistory.capacity
    else { return false }
    let changed = (next.count, next.sequence, next.lastTick, next.dropped)
      != (summary.count, summary.sequence, summary.lastTick, summary.dropped)
    summary = next
    oldest = next.count > 0 ? row(at: next.firstTick) : nil
    latest = next.count > 0 ? row(at: .max) : nil
    return changed
  }

  func row(at tick: UInt64) -> PhysicsV1? {
    var value = PhysicsV1()
    return borrow().map { cursor($0, tick, &value) } == 1 ? value : nil
  }

  func samples(from first: UInt64, through last: UInt64) -> [PhysicsV1] {
    guard summary.count > 0, first <= last, let view = borrow() else { return [] }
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

  /// How long the main and the side brush motor had been driven.
  func brushSeconds(at tick: UInt64) -> SIMD2<Double> {
    var value = SIMD2<Double>()
    return borrow().map { brushTime($0, tick, &value) } == 1 ? value : SIMD2(summary.mainSeconds, summary.sideSeconds)
  }
  func readSweeps(through tick: UInt64, side: Int, after offset: UInt64,
                  into buffer: inout [Sweep], range: inout SweepRange) -> Int {
    guard let view = borrow(), !buffer.isEmpty else { return -1 }
    buffer[0] = Sweep()
    range = SweepRange()
    let capacity = UInt32(buffer.count)
    return Int(sweeps(view, tick, UInt32(side), offset, &buffer, capacity, &range))
  }
}
