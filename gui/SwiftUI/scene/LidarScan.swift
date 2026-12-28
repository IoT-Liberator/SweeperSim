// SPDX-License-Identifier: Apache-2.0
import Foundation

struct Beam: Equatable, Sendable {
  let tick: UInt64
  let bin: Int
  let ox, oy, x, y, distance: Double
  /// Where panes of glass turned the light, and after that where it really
  /// ended (`x`, `y` is where the scanner takes it to have). Empty without a turn.
  let mirrored: [SIMD2<Double>]
  init(tick: UInt64, bin: Int, ox: Double, oy: Double, x: Double, y: Double, distance: Double,
       mirrored: [SIMD2<Double>] = []) {
    (self.tick, self.bin, self.ox, self.oy, self.x, self.y, self.distance) = (tick, bin, ox, oy, x, y, distance)
    self.mirrored = mirrored
  }
  /// Where the part of the ray from the lens ends, and where its light did.
  var straightEnd: SIMD2<Double> { mirrored.first ?? SIMD2(x, y) }
  var end: SIMD2<Double> { mirrored.last ?? SIMD2(x, y) }

  /// `mirrored` from a row's four places of two doubles.
  static func mirrored<Path>(_ path: Path, turns: UInt32) -> [SIMD2<Double>] {
    guard turns > 0 else { return [] }
    return withUnsafeBytes(of: path) { raw in
      let v = raw.bindMemory(to: Double.self)
      return (0...min(Int(turns), v.count / 2 - 1)).map { SIMD2(v[2 * $0], v[2 * $0 + 1]) }
    }
  }

  init(_ ray: LiveRay) {
    tick = ray.tick; bin = Int(ray.bin)
    ox = ray.ox; oy = ray.oy; x = ray.x; y = ray.y; distance = ray.distance
    mirrored = Self.mirrored(ray.path, turns: ray.turns)
  }
}
/// A sample as the sweep projection takes it.
struct LiveRay {
  var tick: UInt64, bin: UInt32, turns: UInt32
  var ox, oy, x, y, distance: Double
  var path: (Double, Double, Double, Double, Double, Double, Double, Double) = (0, 0, 0, 0, 0, 0, 0, 0)
}

/// One sweep as the scene draws it and the bench exports it. Tick selection,
/// echo statistics and CSV conventions are owned by the Rust projection.
final class ScanHistory {
  private struct Summary {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var count: UInt32 = 0, hits: UInt32 = 0, last: UInt32 = 0, flags: UInt32 = 0
    var minimum = 0.0, maximum = 0.0
    var beams: UnsafePointer<LiveRay>?
  }
  private let api: TraceLibrary?
  private let bench: OpaquePointer?
  init(api: TraceLibrary? = TraceLibrary.bundled) {
    self.api = api
    bench = api?.benchCreate()
  }
  deinit { if let bench { api?.benchFree(bench) } }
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
      withUnsafeMutableBytes(of: &row.path) { out in ray.mirrored.withUnsafeBytes { out.copyMemory(from: $0) } }
      return row
    }
    var data = Summary()
    let status = input.withUnsafeBytes {
      api.benchScan(bench, mode, x, y, $0.baseAddress, UInt32(input.count), &data)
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
  func csv() throws -> String {
    guard let api, let bench else { throw CocoaError(.executableLink) }
    return try api.raysCSV(bench)
  }
}
