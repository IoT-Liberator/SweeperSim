// SPDX-License-Identifier: Apache-2.0
import Foundation

struct Beam: Decodable, Sendable {
  let tick: UInt64
  let bin: Int
  let ox, oy, x, y, distance: Double
  init(from decoder: Decoder) throws {
    var a = try decoder.unkeyedContainer()
    tick = try a.decode(UInt64.self)
    bin = try a.decode(Int.self)
    ox = try a.decode(Double.self)
    oy = try a.decode(Double.self)
    x = try a.decode(Double.self)
    y = try a.decode(Double.self)
    distance = try a.decode(Double.self)
  }

  init(_ ray: LiveRay) {
    tick = ray.tick; bin = Int(ray.bin)
    ox = ray.ox; oy = ray.oy; x = ray.x; y = ray.y; distance = ray.distance
  }
}
struct ScanState: Decodable, Sendable {
  let total: UInt64
  let hz, bins: Int
  let range: Double
  let pose: [Double]
  let rays: [Beam]
  let preview: [Beam]?
}

/// Typed bench binding. The display caches one sweep and the points the
/// shared reader publishes. Tick selection, preview handling, echo statistics,
/// drive pairs and CSV conventions are owned by the Rust projection.
final class ScanHistory {
  private struct Summary {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var count: UInt32 = 0, hits: UInt32 = 0, last: UInt32 = 0, flags: UInt32 = 0
    var minimum = 0.0, maximum = 0.0
    var beams: UnsafePointer<LiveRay>?
  }
  private struct Drive {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var tick: UInt64 = 0, duty = 0.0, speed = 0.0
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
  func setBeams(_ measurements: [Beam]) { update(2, measurements, 0, 0) }
  func append(_ state: ScanState) {
    let x = state.pose[0], y = state.pose[1]
    if let preview = state.preview { update(1, preview, x, y) }
    if state.preview == nil || !state.rays.isEmpty { update(0, state.rays, x, y) }
  }
  private func update(_ mode: UInt32, _ measurements: [Beam], _ x: Double, _ y: Double) {
    guard let api, let bench else { return }
    let input = measurements.compactMap { ray -> LiveRay? in
      guard let bin = UInt32(exactly: ray.bin) else { return nil }
      return LiveRay(tick: ray.tick, bin: bin, reserved: 0, ox: ray.ox, oy: ray.oy,
                     x: ray.x, y: ray.y, distance: ray.distance)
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
  func drive(_ state: Snapshot) -> (tick: UInt64, duty: Double, speed: Double)? {
    guard let api, let bench else { return nil }
    var sample = Drive()
    let m = state.motion
    let present: UInt32 = (m != nil ? 1 : 0) | (state.sensors != nil ? 2 : 0) | (state.lidar != nil ? 4 : 0)
    guard api.benchDrive(bench, state.ticks, present, m?.duty[0] ?? 0, m?.duty[1] ?? 0,
                         m?.wheels[0] ?? 0, m?.wheels[1] ?? 0, &sample) == 1, sample.abi == 1
    else { return nil }
    return (sample.tick, sample.duty, sample.speed)
  }
  func csv() throws -> String {
    guard let api, let bench else { throw CocoaError(.executableLink) }
    return try api.raysCSV(bench)
  }
}
