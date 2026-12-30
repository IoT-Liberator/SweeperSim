// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One measurement of the scanner, as the views draw it.
struct Beam: Equatable, Sendable {
  let tick: UInt64
  let bin: Int
  /// Where the light left and ended: x, y and height.
  let ox, oy, oz, x, y, z, distance: Double
  /// Where panes of glass turned the light, and after that where it really
  /// ended (`x`, `y`, `z` is where the scanner takes it to have). Empty without
  /// a turn.
  let mirrored: [SIMD3<Double>]
  init(tick: UInt64, bin: Int, ox: Double, oy: Double, oz: Double = 0, x: Double, y: Double, z: Double = 0,
       distance: Double, mirrored: [SIMD3<Double>] = []) {
    (self.tick, self.bin, self.distance, self.mirrored) = (tick, bin, distance, mirrored)
    (self.ox, self.oy, self.oz, self.x, self.y, self.z) = (ox, oy, oz, x, y, z)
  }
  var origin: SIMD3<Double> { SIMD3(ox, oy, oz) }
  /// Where the part of the ray from the lens ends, and where its light did.
  var straightEnd: SIMD3<Double> { mirrored.first ?? SIMD3(x, y, z) }
  var end: SIMD3<Double> { mirrored.last ?? SIMD3(x, y, z) }

  /// `mirrored` of a row with `turns`, from the row's four places.
  static func mirrored(turns: UInt32, place: (Int) -> SIMD3<Double>) -> [SIMD3<Double>] {
    turns > 0 ? (0...min(Int(turns), 3)).map(place) : []
  }

  /// A row of the run's scan.
  init(_ row: sweepersim_ray_v1) {
    let path = rowArray(row.path, of: Double.self)
    self.init(
      tick: mcuTicks(ns: row.ns), bin: Int(row.bin), ox: row.from.0, oy: row.from.1, oz: row.from.2,
      x: row.to.0, y: row.to.1, z: row.to.2, distance: row.metres,
      mirrored: Self.mirrored(turns: row.turns) { SIMD3(path[3 * $0], path[3 * $0 + 1], path[3 * $0 + 2]) })
  }

  init(_ ray: LiveRay) {
    let path = rowArray(ray.path, of: Double.self), heights = rowArray(ray.z, of: Double.self)
    self.init(
      tick: ray.tick, bin: Int(ray.bin), ox: ray.ox, oy: ray.oy, oz: heights[0], x: ray.x, y: ray.y, z: heights[1],
      distance: ray.distance,
      mirrored: Self.mirrored(turns: ray.turns) { SIMD3(path[2 * $0], path[2 * $0 + 1], heights[2 + $0]) })
  }
}
/// A sample as the sweep projection takes it (view-bench.h).
struct LiveRay {
  var tick: UInt64, bin: UInt32, turns: UInt32
  var ox, oy, x, y, distance: Double
  var path: (Double, Double, Double, Double, Double, Double, Double, Double) = (0, 0, 0, 0, 0, 0, 0, 0)
  /// Heights of where the light left and ended, then of the path's places.
  var z: (Double, Double, Double, Double, Double, Double) = (0, 0, 0, 0, 0, 0)
}

/// The functions of view-bench.h that project a sweep.
final class ScanProjection: @unchecked Sendable {
  let create: @convention(c) () -> OpaquePointer
  let free: @convention(c) (OpaquePointer) -> Void
  let scan: @convention(c) (OpaquePointer, UInt32, Double, Double, UnsafeRawPointer?, UInt32, UnsafeMutableRawPointer)
    -> Int32

  static let bundled = ViewRuntime.bundled.flatMap(ScanProjection.init)

  init?(_ url: URL) {
    guard let handle = AppLibrary.handle(url) else { return nil }
    func symbol<T>(_ name: String, _: T.Type) -> T? {
      dlsym(handle, "sweepersim_native_view_\(name)_v1").map { unsafeBitCast($0, to: T.self) }
    }
    guard let create = symbol("bench_create", (@convention(c) () -> OpaquePointer).self),
      let free = symbol("bench_free", (@convention(c) (OpaquePointer) -> Void).self),
      let scan = symbol(
        "bench_scan",
        (@convention(c) (OpaquePointer, UInt32, Double, Double, UnsafeRawPointer?, UInt32, UnsafeMutableRawPointer)
          -> Int32).self)
    else { return nil }
    (self.create, self.free, self.scan) = (create, free, scan)
  }
}

/// One sweep as the scene draws it. Tick selection and echo statistics are
/// owned by the Rust projection.
final class ScanHistory {
  private struct Summary {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var count: UInt32 = 0, hits: UInt32 = 0, last: UInt32 = 0, flags: UInt32 = 0
    var minimum = 0.0, maximum = 0.0
    var beams: UnsafePointer<LiveRay>?
  }
  private let api: ScanProjection?
  private let bench: OpaquePointer?
  init(api: ScanProjection? = ScanProjection.bundled) {
    self.api = api
    bench = api?.create()
  }
  deinit { if let bench { api?.free(bench) } }
  private(set) var beams = [Beam]()
  private(set) var trail = [CGPoint]()
  private(set) var last: Beam?
  private(set) var hits = 0
  private(set) var minimum: Double?
  private(set) var maximum: Double?

  func setTrail(_ points: [CGPoint]) { trail = points }
  func setBeams(_ measurements: [Beam], preview: Bool = false) { update(preview ? 1 : 2, measurements, 0, 0) }
  private func update(_ mode: UInt32, _ measurements: [Beam], _ x: Double, _ y: Double) {
    guard let api, let bench else { return }
    let input = measurements.compactMap { ray -> LiveRay? in
      guard let bin = UInt32(exactly: ray.bin) else { return nil }
      var row = LiveRay(tick: ray.tick, bin: bin, turns: UInt32(max(0, ray.mirrored.count - 1)),
                        ox: ray.ox, oy: ray.oy, x: ray.x, y: ray.y, distance: ray.distance)
      let path = ray.mirrored.flatMap { [$0.x, $0.y] }, heights = [ray.oz, ray.z] + ray.mirrored.map(\.z)
      withUnsafeMutableBytes(of: &row.path) { out in path.withUnsafeBytes { out.copyMemory(from: $0) } }
      withUnsafeMutableBytes(of: &row.z) { out in heights.withUnsafeBytes { out.copyMemory(from: $0) } }
      return row
    }
    var data = Summary()
    let status = input.withUnsafeBytes {
      api.scan(bench, mode, x, y, $0.baseAddress, UInt32(input.count), &data)
    }
    guard status == 0, data.abi == 1 else { return }
    beams = UnsafeBufferPointer(start: data.beams, count: Int(data.count)).map(Beam.init)
    hits = Int(data.hits)
    minimum = hits == 0 ? nil : data.minimum
    maximum = hits == 0 ? nil : data.maximum
    last = data.flags & 8 == 0 ? nil : beams[Int(data.last)]
    if data.flags & 1 != 0 { trail.removeAll(keepingCapacity: true) }
    if data.flags & 2 != 0 { trail.append(CGPoint(x: x, y: y)) }
  }
}
