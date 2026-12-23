// SPDX-License-Identifier: Apache-2.0
import Foundation

/// One tick is the emulator's 72 MHz accounting unit, not an instruction
/// timestamp measured on a physical S50.
let ticksPerMS: UInt64 = 72_000

struct MotionReport: Decodable, Sendable {
  let tick, ms: UInt64
  let wheels: [Int32]
  // Acceleration [0..2], gyro [3..5], quaternion XYZW [6..9], filtered count [10].
  let values: [Double?]
}
struct MotionState: Decodable, Sendable {
  let command, duty, wheels, pose, imuA, imuG: [Double]
  let pulses: [UInt64]
  let received: UInt64
  let reports: [MotionReport]
}

struct SensorState: Decodable, Sendable {
  struct Event: Decodable, Sendable {
    let tick: UInt64
    let text: String
  }
  let bumper, cliff: Int
  let mm: [Double]
  let points: [[Double]]
  let tlv: [[UInt8]?]
  let changes: [Event]
}
struct Snapshot: Decodable, Sendable {
  let sensors: SensorState?
  let lidar: ScanState?
  let contact: Bool?
  let motion: MotionState?
  let ticks: UInt64
  let regs: [UInt32]
  let peripherals: [UInt32?]
  let vtor: UInt32
  let hclk: UInt32
  let ready: Bool
  let version: Bool
  let replies: UInt64
  let dataBytes: UInt64
  let edges: UInt64
  let ledPwmPct: Double?
  let events: [[UInt64]]
  let error: String?
}

enum BenchError: LocalizedError {
  case message(String)
  var errorDescription: String? {
    switch self {
    case .message(let text): return text
    }
  }
}

/// What "run until" waits for on the bench.
enum BenchGoal { case reply, imu }

/// The views of one bench's thread, made before the run starts.
struct BenchReaders: @unchecked Sendable {
  let physics: PhysicsReader?
  let truth: TruthReader?
}

/// Replies of one in-process bench, one line per command.
private final class BenchReplies: @unchecked Sendable {
  private let ready = NSCondition()
  private var partial = Data()
  private var lines = [Data]()
  private var status: Int32?

  func append(_ data: Data) {
    ready.lock()
    partial.append(data)
    while let end = partial.firstIndex(of: 10) {
      lines.append(partial.subdata(in: partial.startIndex..<end))
      partial.removeSubrange(partial.startIndex...end)
    }
    ready.signal()
    ready.unlock()
  }

  func finish(_ status: Int32) {
    ready.lock()
    self.status = status
    ready.broadcast()
    ready.unlock()
  }

  var ended: Bool {
    ready.lock()
    defer { ready.unlock() }
    return status != nil
  }

  /// The next complete line, or nil once the bench has ended with none left.
  func next() -> Data? {
    ready.lock()
    defer { ready.unlock() }
    while lines.isEmpty && status == nil { ready.wait() }
    return lines.isEmpty ? nil : lines.removeFirst()
  }
}

/// One MCU bench on its own thread inside the app.
private struct BenchRun {
  let runtime: NativeRuntime
  let readers: BenchReaders
  let replies = BenchReplies()

  init(library: URL, image: Data, ram: Int, robot: String?) throws {
    runtime = try NativeRuntime.open(library: library)
    readers = BenchReaders(
      physics: runtime.physicsReader(bench: true), truth: runtime.truthReader())
    let replies = replies
    let started = runtime.start(
      .bench(image: image, ramKiB: ram, robot: robot),
      onData: { replies.append($0) },
      onExit: { replies.finish($0) })
    guard started else { throw BenchError.message("The emulator did not start.") }
  }

  /// The control channel never blocks; it refuses a command only while
  /// another call holds it for a moment, or once the bench has ended.
  func send(_ command: String) -> Bool {
    for _ in 0..<2000 {
      if runtime.send(command) { return true }
      if replies.ended { return false }
      usleep(500)
    }
    return false
  }

  func stop() {
    _ = send("quit")
  }
}

/// One owner of the command stream. No GUI work is performed during the
/// synchronous exchange with the firmware worker, which is a thread of this
/// process with an MCU of its own.
actor Engine {
  private var run: BenchRun?
  var readers: BenchReaders? { run?.readers }
  private let library: URL
  /// Pass the app bundle's `Frameworks/libsweepersim_engine.dylib`.
  init(_ library: URL) { self.library = library }

  func close() {
    run?.stop()
    run = nil
  }

  func start(image: Data, ram: Int, robot: String? = nil) throws -> Snapshot {
    close()
    guard image.count <= 256 * 1024 else {
      throw BenchError.message("The image exceeds the 256 KiB of flash.")
    }
    run = try BenchRun(library: library, image: image, ram: ram, robot: robot)
    return try request("state")
  }

  /// Target the start of each quantum on the same monotonic time line.
  /// A late wakeup must not shift all subsequent deadlines. The full response
  /// is always handed to the main actor, including an in-flight pause.
  func play(
    rate: Double, requestVersion: Bool,
    deliver: @MainActor @Sendable (Snapshot) -> Double?
  ) async throws {
    let clock = SuspendingClock()
    var next = clock.now
    var speed = rate
    if requestVersion && !Task.isCancelled {
      guard let newRate = await deliver(try request("version")) else { return }
      speed = newRate
    }
    while !Task.isCancelled {
      let count = UInt64(1_440_000 * (speed == 0 ? 1 : speed))
      let state = try request("step \(count)")
      guard let newRate = await deliver(state), !Task.isCancelled else { return }
      if newRate != speed {
        next = clock.now
        speed = newRate
      }
      if speed > 0 {
        next += .milliseconds(20)
        if next > clock.now {
          try? await clock.sleep(until: next, tolerance: .zero)
        }
      }
    }
  }

  func request(_ command: String) throws -> Snapshot {
    guard let run else { throw BenchError.message("Emulator inactiv") }
    guard run.send(command), let line = run.replies.next() else {
      throw BenchError.message("The emulator has closed.")
    }
    // A run that failed outright reports why on its only line.
    let failure = Data("BENCH_ERROR ".utf8)
    if line.starts(with: failure) {
      throw BenchError.message(String(decoding: line.dropFirst(failure.count), as: UTF8.self))
    }
    let reply = try JSONDecoder().decode(Snapshot.self, from: line)
    guard reply.regs.count == 23, reply.peripherals.count == 13 else {
      throw BenchError.message("Incomplete register set")
    }
    return reply
  }
}
