// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The viewer and the engine have separate responsibilities. An application
/// always uses its bundled view, even when a session loads an older engine.
/// Standalone checks may supply their own copy of the same Rust library.
enum ViewRuntime {
  static var bundled: URL? {
    guard Bundle.main.bundleURL.pathExtension == "app" else { return nil }
    return Bundle.main.privateFrameworksURL?.appendingPathComponent("libsweepersim_engine.dylib")
  }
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
  private typealias SetFlag = @convention(c) (OpaquePointer, UInt32) -> Int32
  private typealias Observe3D = @convention(c) (
    OpaquePointer, Double, Double, Double, Double, Double, Double, Double) -> Int32
  private typealias Send = @convention(c) (OpaquePointer, UnsafePointer<UInt8>, UInt32) -> Int32
  private typealias Receive = @convention(c) (OpaquePointer, UnsafeMutableRawPointer, UInt32) -> Int32
  private typealias Sweeps = @convention(c) (
    OpaquePointer, UInt64, UInt32, UInt64, UnsafeMutableRawPointer?, UInt32, UnsafeMutableRawPointer) -> Int32

  struct Stats {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), count: UInt32 = 0, model: UInt32 = 0
    var firstTick: UInt64 = 0, lastTick: UInt64 = 0, dropped: UInt64 = 0, sequence: UInt64 = 0
    var brushSeconds = 0.0
  }

  struct Map {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), state: UInt32 = 0, flags: UInt32 = 0
    var x: UInt32 = 0, y: UInt32 = 0, width: UInt32 = 0, height: UInt32 = 0
    var routeCount: UInt32 = 0, pairCount: UInt32 = 0
    var gridRevision: UInt64 = 0
    var xMM = 0.0, yMM = 0.0, yaw = 0.0, angle = 0.0, tx = 0.0, ty = 0.0, rms = 0.0, peak = 0.0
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

  struct Compass {
    var tick: UInt64 = 0, ap: UInt64 = 0
    var gain = 0.0
    var x: Int16 = 0, y: Int16 = 0, z: Int16 = 0
    var addr: UInt8 = 0, meta: UInt8 = 0
  }

  struct Electrical {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride), epoch: UInt32 = 0, flags: UInt32 = 0
    var powerCount: UInt32 = 0, available: UInt32 = 0
    var powerTick: UInt64 = 0
    private var values: (Float,Float,Float,Float,Float,Float,Float,Float,Float,
                         Float,Float,Float,Float,Float,Float,Float,Float,Float)
      = (0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0)
    var first = Compass(), second = Compass()
    var power: [Float] { withUnsafeBytes(of: values) { Array($0.bindMemory(to: Float.self)) } }
  }

  /// `SweeperSimViewRoomsV1` and `SweeperSimViewRoomLabelV1` (view.h).
  struct Rooms {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var x: UInt32 = 0, y: UInt32 = 0, width: UInt32 = 0, height: UInt32 = 0, count: UInt32 = 0, reserved: UInt32 = 0
    var revision: UInt64 = 0
  }
  struct RoomLabel {
    var id: UInt32 = 0, column: UInt32 = 0, row: UInt32 = 0, cells: UInt32 = 0
  }
  private typealias ReadRooms = @convention(c) (
    OpaquePointer, UnsafeMutableRawPointer, UnsafeMutablePointer<UInt8>?, UInt32, UnsafeMutableRawPointer?, UInt32
  ) -> Int32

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
  private let mapLine, clockLine: Send?
  private let map: Read?
  private let cells, route: Receive?
  private let mapRoomsCall: ReadRooms?
  private let telemetry: Send?
  private let electrical: Read?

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
    mapLine = symbol("map_line", Send.self)
    clockLine = symbol("clock_line", Send.self)
    map = symbol("map", Read.self)
    cells = symbol("cells", Receive.self)
    route = symbol("route", Receive.self)
    mapRoomsCall = symbol("map_rooms", ReadRooms.self)
    telemetry = symbol("telemetry", Send.self)
    electrical = symbol("electrical", Read.self)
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
  func observe(_ sample: TruthV1) {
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

  var hasMap: Bool { mapLine != nil && clockLine != nil && map != nil && cells != nil && route != nil }
  @discardableResult func line(_ value: String, clock: Bool = false) -> Bool {
    guard let send = clock ? clockLine : mapLine else { return false }
    var text = value
    return text.withUTF8 { bytes in
      guard let address = bytes.baseAddress else { return false }
      return send(view, address, UInt32(bytes.count)) >= 0
    }
  }
  func mapState() -> Map? {
    var value = Map()
    guard let map, map(view, &value) >= 0, value.abi == 1 else { return nil }
    return value
  }
  func grid(count: Int) -> [UInt8]? {
    guard let cells, count > 0 else { return nil }
    var result = [UInt8](repeating: 0, count: count)
    return cells(view, &result, UInt32(count)) == count ? result : nil
  }
  /// The robot's rooms: their box and, when `after` is not the current
  /// revision, the cells and the labels. nil with a library without them.
  func rooms(after revision: UInt64) -> (info: Rooms, cells: [UInt8], labels: [RoomLabel])? {
    guard let mapRoomsCall else { return nil }
    var info = Rooms()
    guard mapRoomsCall(view, &info, nil, 0, nil, 0) == 0, info.abi == 1 else { return nil }
    guard info.revision != revision, info.count > 0, info.width <= 1024, info.height <= 1024, info.count <= 31
    else { return (info, [], []) }
    var cells = [UInt8](repeating: 0, count: Int(info.width) * Int(info.height))
    var labels = [RoomLabel](repeating: RoomLabel(), count: Int(info.count))
    let capacity = UInt32(cells.count), labelCapacity = UInt32(labels.count)
    let status = labels.withUnsafeMutableBytes { bytes in
      mapRoomsCall(view, &info, &cells, capacity, bytes.baseAddress, labelCapacity)
    }
    return status == 0 ? (info, cells, labels) : nil
  }
  func path(count: Int) -> [SIMD2<Double>]? {
    guard count > 0 else { return [] }
    guard let route else { return nil }
    var result = [SIMD2<Float>](repeating: .zero, count: count)
    guard route(view, &result, UInt32(count)) == count else { return nil }
    return result.map { SIMD2<Double>($0) }
  }

  /// Explicitly supplied local archive bytes. No file is opened by the view.
  func ingest(_ data: Data) -> Electrical? {
    guard let telemetry, let electrical else { return nil }
    if !data.isEmpty {
      guard let count = UInt32(exactly: data.count), data.withUnsafeBytes({ bytes in
        telemetry(view, bytes.baseAddress!.assumingMemoryBound(to: UInt8.self), count)
      }) >= 0 else { return nil }
    }
    var state = Electrical()
    guard electrical(view, &state) >= 0, state.abi == 1 else { return nil }
    return state
  }
}
