// SPDX-License-Identifier: Apache-2.0
import Foundation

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
  private typealias SetFlag = @convention(c) (OpaquePointer, UInt32) -> Int32
  private typealias Observe3D = @convention(c) (
    OpaquePointer, Double, Double, Double, Double, Double, Double, Double) -> Int32
  private typealias Sweeps = @convention(c) (
    OpaquePointer, UInt64, UInt32, UInt64, UnsafeMutableRawPointer?, UInt32, UnsafeMutableRawPointer) -> Int32

  struct Stats {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), count: UInt32 = 0, model: UInt32 = 0
    var firstTick: UInt64 = 0, lastTick: UInt64 = 0, dropped: UInt64 = 0, sequence: UInt64 = 0
    var brushSeconds = 0.0
  }

  struct Sweep {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), tick: UInt64 = 0
    var ax: Float = 0, ay: Float = 0, az: Float = 0
    var bx: Float = 0, by: Float = 0, bz: Float = 0
    var tx: Float = 0, ty: Float = 0, tz: Float = 0
    var join: UInt32 = 0
    var a: SIMD3<Double> { SIMD3(Double(ax), Double(ay), Double(az)) }
    var b: SIMD3<Double> { SIMD3(Double(bx), Double(by), Double(bz)) }
    var tip: SIMD3<Double> { SIMD3(Double(tx), Double(ty), Double(tz)) }
  }

  struct SweepRange {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var revision: UInt64 = 0, first: UInt64 = 0, end: UInt64 = 0
  }

  private let library: UnsafeMutableRawPointer
  private let view: OpaquePointer
  private let free: Free
  private let reset: Command
  private let push: Push
  private let history: History
  private let cursor: Cursor
  private let stats: Read
  private let cleaning: SetFlag?
  private let cleanCommand: SetFlag?
  private let observe3D: Observe3D?
  private let sweeps: Sweeps?
  private let brushTime: Cursor?

  init?(library engine: URL, packaged: URL? = ViewRuntime.bundled) {
    let url = packaged ?? engine
    guard url.isFileURL, let lib = dlopen(url.path, RTLD_LOCAL | RTLD_NOW) else { return nil }
    func symbol<T>(_ name: String, _ type: T.Type) -> T? {
      dlsym(lib, "sweepersim_native_view_" + name + "_v1").map { unsafeBitCast($0, to: T.self) }
    }
    guard let create = symbol("create", Create.self), let free = symbol("free", Free.self),
          let reset = symbol("reset", Command.self), let push = symbol("push", Push.self),
          let history = symbol("history", History.self), let cursor = symbol("cursor", Cursor.self),
          let stats = symbol("stats", Read.self), let handle = create()
    else { dlclose(lib); return nil }
    self.library = lib
    self.view = handle
    self.free = free
    self.reset = reset
    self.push = push
    self.history = history
    self.cursor = cursor
    self.stats = stats
    cleaning = symbol("cleaning", SetFlag.self)
    cleanCommand = symbol("clean_command", SetFlag.self)
    observe3D = symbol("observe_3d", Observe3D.self)
    sweeps = symbol("sweeps", Sweeps.self)
    brushTime = symbol("brush_time", Cursor.self)
  }

  deinit {
    free(view)
    dlclose(library)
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

  var hasBrushes: Bool { cleaning != nil && cleanCommand != nil && observe3D != nil && sweeps != nil && brushTime != nil }
  @discardableResult func command(_ code: UInt32 = 0) -> Bool { cleanCommand?(view, code) == 1 }
  func request(_ enabled: Bool) { _ = cleaning?(view, enabled ? 1 : 0) }
  func observe(_ sample: BrushTruth) {
    _ = observe3D?(view, Double(sample.ticks) / 72_000_000, sample.x, sample.y, sample.yaw,
                   sample.floorZ + sample.z, sample.roll, sample.pitch)
  }
  func brushSeconds(at tick: UInt64) -> Double {
    var value = 0.0
    return brushTime?(view, tick, &value) == 1 ? value : summary.brushSeconds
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
