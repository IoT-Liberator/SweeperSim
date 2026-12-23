// SPDX-License-Identifier: Apache-2.0
import Combine
import Foundation

/// The C layout of sweepersim_native_physics_v1, sampled at the beginning of each
/// physics step. All left/right pairs follow the model's +Y / −Y convention.
struct PhysicsV1: Sendable, Equatable {
  static let size: UInt32 = 232
  static let stepTicks: UInt64 = 180_000

  var abi: UInt32 = 0, size = PhysicsV1.size, run: UInt32 = 0, epoch: UInt32 = 0
  var sequence: UInt64 = 0, ticks: UInt64 = 0
  var roll = 0.0, pitch = 0.0  // radians
  /// Specific force at the axle reference, body +X forward, +Y left,
  /// +Z up (+g at rest), m/s². Angular velocity around body +Z in rad/s.
  var accelX = 0.0, accelY = 0.0, accelZ = 0.0, yawRate = 0.0
  /// Travel from the SDF pose (+ into the body), then spring compression
  /// from the spring's unloaded position, both in metres.
  var suspensionL = 0.0, suspensionR = 0.0, compressionL = 0.0, compressionR = 0.0
  var angleL = 0.0, angleR = 0.0, speedL = 0.0, speedR = 0.0  // rad, rad/s
  var rimL = 0.0, rimR = 0.0, loadL = 0.0, loadR = 0.0  // m/s, N
  var swivel = 0.0, roller = 0.0  // rad about the fork's +Z, then local +Y
  var bumper = 0.0, cap = 0.0  // m, negative when pressed
  var head = 0.0, rpm = 0.0  // beam angle from +X, counterclockwise, and rpm
  var flags: UInt32 = 0, model: UInt32 = 0
  var hasHead: Bool { flags & 1 != 0 }
  var spinning: Bool { flags & 2 != 0 }
  var slipL: Bool { flags & 4 != 0 }
  var slipR: Bool { flags & 8 != 0 }
  var hasCap: Bool { flags & 16 != 0 }
  var hasRoller: Bool { flags & 32 != 0 }
}

/// Stateless calls on the runtime. Display reads neither advance the
/// analyzer cursor nor copy the intervening samples. Holding the runtime
/// here keeps its library loaded across the last render callback.
final class PhysicsReader: @unchecked Sendable {
  typealias Call = @convention(c) (
    UInt32, UInt32, UInt64, UnsafeMutableRawPointer?, UInt32, UnsafeMutablePointer<UInt64>?
  ) -> Int32

  private let keepAlive: AnyObject
  private let call: Call
  private let source: UInt32
  private let previousRun: UInt32
  typealias SoftCall = @convention(c) (UInt32, UInt32, UnsafeMutablePointer<Float>?, UInt32) -> Int32
  private let soft: SoftCall?

  /// Created before starting the new worker. An earlier session may still
  /// have a final snapshot in the same loaded library until then.
  init(keepAlive: AnyObject, call: @escaping Call, bench: Bool, soft: SoftCall? = nil) {
    self.soft = soft
    self.keepAlive = keepAlive
    self.call = call
    source = bench ? 1 : 0
    var previous = PhysicsV1()
    var dropped: UInt64 = 0
    let count = call(bench ? 1 : 0, 0, .max, &previous, 1, &dropped)
    previousRun = count == 1 ? previous.run : 0
  }

  private func valid(_ row: PhysicsV1) -> Bool {
    row.abi == 1 && row.size == PhysicsV1.size && row.run != 0 && row.run != previousRun
      && row.sequence > 0 && (row.flags >> 6) & 1 == source
  }

  func read() -> PhysicsV1? {
    var row = PhysicsV1()
    var dropped: UInt64 = 0
    return call(source, 0, .max, &row, 1, &dropped) == 1 && valid(row) ? row : nil
  }

  func preview(_ skin: NativeRuntime.SoftPreview) throws -> [Float] {
    guard let runtime = keepAlive as? NativeRuntime else { return skin.triangles }
    return try runtime.softPreview(skin)
  }

  /// Use the identity of this source's newest row. A concurrent reset or
  /// publication can miss one frame but cannot substitute another world.
  func readSoft(into data: inout [Float]) -> Int32 {
    guard let soft, let row = read() else { return -1 }
    return data.withUnsafeMutableBufferPointer {
      soft(row.run, row.epoch, $0.baseAddress, UInt32($0.count / 10))
    }
  }

  /// Copy at most one ring into reusable storage. Each consumer owns its
  /// cursor. A race without a readable prefix leaves the cursor unchanged.
  func copy(after last: PhysicsV1?, into rows: inout [PhysicsV1]) -> (count: Int, dropped: UInt64) {
    if last == nil && read() == nil { return (0, 0) }
    if rows.isEmpty { rows = Array(repeating: PhysicsV1(), count: 8192) }
    var dropped: UInt64 = 0
    let n = rows.withUnsafeMutableBufferPointer { buffer in
      buffer[0].size = PhysicsV1.size
      return Int(call(source, last?.run ?? 0, last?.sequence ?? 0, buffer.baseAddress,
                      UInt32(buffer.count), &dropped))
    }
    guard n > 0, n <= rows.count, valid(rows[0]), valid(rows[n - 1]) else { return (0, 0) }
    return (n, dropped)
  }
}

/// Observable display cursor into the Rust view. Only the reusable read
/// buffer lives here. The runtime owns retention, reset, range and drop rules.
@MainActor final class PhysicsHistory: ObservableObject {
  static let capacity = 48_000
  @Published private(set) var revision = 0
  private var batch = [PhysicsV1]()
  private(set) var shared: NativeView?
  var count: Int { Int(shared?.summary.count ?? 0) }
  var dropped: UInt64 { shared?.summary.dropped ?? 0 }
  var oldest: PhysicsV1? { shared?.oldest }
  var latest: PhysicsV1? { shared?.latest }

  func attach(library: URL, packaged: URL? = ViewRuntime.bundled) {
    shared = NativeView(library: library, packaged: packaged)
  }

  func clear() {
    shared?.clear()
    revision += 1
  }

  func drain(_ reader: PhysicsReader?) {
    guard let reader, let shared else { return }
    let copied = reader.copy(after: latest, into: &batch)
    guard shared.append(batch, count: copied.count, dropped: copied.dropped) else { return }
    revision += 1
  }

  func samples(from start: UInt64, through end: UInt64) -> [PhysicsV1] {
    shared?.samples(from: start, through: end) ?? []
  }
}
