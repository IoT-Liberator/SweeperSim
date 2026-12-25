// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What fills one processor slot, as the engine's configuration names it.
enum SlotFile: Equatable, Sendable {
  /// The user's own raw MCU image.
  case image(URL)
  /// The robot maker's.
  case vendorImage(URL)
  case bootDirectory(URL, kernel: URL?)
  case flashImage(URL)
  case registerLibrary(URL)
  case firmwareLibrary(URL)

  var file: URL {
    switch self {
    case .image(let url), .vendorImage(let url), .bootDirectory(let url, _), .flashImage(let url),
      .registerLibrary(let url), .firmwareLibrary(let url):
      url
    }
  }

  fileprivate var json: [String: String] {
    switch self {
    case .image(let url): ["image": url.path]
    case .vendorImage(let url): ["vendor_image": url.path]
    case .bootDirectory(let url, let kernel):
      ["boot_directory": url.path].merging(kernel.map { ["kernel": $0.path] } ?? [:]) { a, _ in a }
    case .flashImage(let url): ["flash_image": url.path]
    case .registerLibrary(let url): ["register_library": url.path]
    case .firmwareLibrary(let url): ["firmware_library": url.path]
    }
  }
}

/// What a session is asked to run (`sweepersim_open_v1`).
struct SessionRequest: Equatable, Sendable {
  enum Kind: Sendable {
    /// The emulated board.
    case board
    /// Firmware libraries on this computer.
    case firmware
    /// The MCU alone, driven by hand.
    case bench
  }
  var kind: Kind
  var robot: String
  var scene: URL
  var slots: [String: SlotFile]
  /// Where an emulated Linux finds its ARM emulator.
  var unicornLibrary: URL?
  var shimDirectory: URL?
  var mapSaving = false
  /// Virtual seconds; zero runs until stopped.
  var seconds = 0.0

  /// The bench samples this often, in virtual milliseconds.
  private static let benchSample = 20

  func configuration(pace: Double, recordDescriptor: Int32?) throws -> Data {
    var json: [String: Any] = [
      "robot": robot, "scene": scene.path, "slots": slots.mapValues(\.json),
      "pace": pace == 0 ? "maximum" : pace as Any, "map_saving": mapSaving,
    ]
    var host = [String: String]()
    host["unicorn_library"] = unicornLibrary?.path
    host["shim_dir"] = shimDirectory?.path
    json["host"] = host
    if seconds > 0 { json["end_ns"] = UInt64(seconds * 1e9) }
    if kind == .bench { json["signal_interval_ms"] = Self.benchSample }
    json["record_descriptor"] = recordDescriptor
    return try JSONSerialization.data(withJSONObject: json)
  }
}

/// A `sweepersim_pose_v1` row: where the robot truly is, in scene metres and
/// radians at a virtual time.
struct PoseRow: Equatable, Sendable {
  var ns: UInt64 = 0
  var x = 0.0, y = 0.0, yaw = 0.0
}

/// Where a run stands, as every command replies.
struct SessionReply: Decodable, Sendable {
  let state: String
  /// Virtual time reached, in nanoseconds.
  let ns: UInt64
  /// Why the run failed.
  let error: String?
}

/// A command of `session.h`.
enum SessionCommand: Sendable {
  case info, start, resume, pause, stop
  case runUntil(BenchGoal)
  case step(ns: UInt64)
  case pace(Double)
  case trace(Bool)
  case robotMap(Double?)
  case button(String)
  case drive(Double, Double)
  case place([Double])
  case console(Data)

  var json: Any {
    switch self {
    case .info: "info"
    case .start: "start"
    case .resume: "resume"
    case .pause: "pause"
    case .stop: "stop"
    case .runUntil(let goal): ["run_until": goal == .reply ? "mcu_reply" : "imu_read"]
    case .step(let ns): ["step": ns]
    case .pace(let factor): ["pace": factor == 0 ? "maximum" : factor as Any]
    case .trace(let on): ["trace": on]
    case .robotMap(let period): ["robot_map": period as Any? ?? NSNull()]
    case .button(let id): ["input": ["button": ["id": id, "hold_ms": 250]]]
    case .drive(let v, let w): ["input": ["drive": [v, w]]]
    case .place(let pose): ["input": ["place": pose]]
    case .console(let bytes):
      ["input": ["console": bytes.map { String(format: "%02X", $0) }.joined()]]
    }
  }
}

private struct EngineRefusal: LocalizedError {
  let errorDescription: String?
}

/// One run of the engine, through the five functions of `session.h`. Commands
/// come from one thread at a time and the text from another; both may wait, so
/// neither is the main thread.
final class EngineSession: @unchecked Sendable {
  private typealias Write = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Open = @convention(c) (
    UnsafePointer<CChar>, UnsafeMutablePointer<OpaquePointer?>, Write, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias Command = @convention(c) (
    OpaquePointer, UnsafePointer<CChar>, Write, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias Read = @convention(c) (
    OpaquePointer, UInt32, UInt64, UnsafeMutableRawPointer, UInt32, UnsafeMutablePointer<UInt64>
  ) -> Int32
  private typealias Close = @convention(c) (OpaquePointer) -> Void

  private static let collect: Write = { user, bytes, count in
    guard let user, let bytes, count > 0 else { return }
    user.assumingMemoryBound(to: Data.self).pointee.append(bytes, count: count)
  }

  /// Keeps the library loaded as long as the session.
  private let library: NativeRuntime
  private let handle: OpaquePointer
  private let commandCall: Command
  private let readCall: Read
  private let closeCall: Close
  private var cursor: UInt64 = 0
  private var buffer = [UInt8](repeating: 0, count: 64 * 1024)
  private var poseCursor: UInt64 = 0, trailRevision: UInt64 = 0
  private var poseRows = [PoseRow](repeating: PoseRow(), count: 256)
  private lazy var trailRows = [CGPoint](repeating: .zero, count: LinuxTrail.limit)

  init(_ library: NativeRuntime, configuration: Data) throws {
    let open = try library.symbol("sweepersim_open_v1", as: Open.self)
    commandCall = try library.symbol("sweepersim_command_v1", as: Command.self)
    readCall = try library.symbol("sweepersim_read_v1", as: Read.self)
    closeCall = try library.symbol("sweepersim_close_v1", as: Close.self)
    var made: OpaquePointer?
    var refusal = Data()
    let status = withUnsafeMutablePointer(to: &refusal) { refusal in
      String(decoding: configuration, as: UTF8.self).withCString {
        open($0, &made, Self.collect, refusal)
      }
    }
    guard status == 0, let made else {
      throw EngineRefusal(errorDescription: String(decoding: refusal, as: UTF8.self))
    }
    self.library = library
    handle = made
  }

  deinit { closeCall(handle) }

  @discardableResult
  func command(_ command: SessionCommand) throws -> SessionReply {
    let json = try JSONSerialization.data(withJSONObject: command.json, options: .fragmentsAllowed)
    var reply = Data()
    let status = withUnsafeMutablePointer(to: &reply) { reply in
      String(decoding: json, as: UTF8.self).withCString {
        commandCall(handle, $0, Self.collect, reply)
      }
    }
    guard status == 0 else { throw EngineRefusal(errorDescription: String(decoding: reply, as: UTF8.self)) }
    return try JSONDecoder().decode(SessionReply.self, from: reply)
  }

  /// Rows of `kind` after `cursor`, which moves on. `rows` holds them.
  private func fill<Row>(_ kind: UInt32, _ cursor: inout UInt64, _ rows: inout [Row]) throws -> Int {
    var next = cursor
    let count = rows.withUnsafeMutableBytes {
      readCall(handle, kind, cursor, $0.baseAddress!, UInt32($0.count / MemoryLayout<Row>.stride), &next)
    }
    guard count >= 0 else { throw EngineRefusal(errorDescription: L.errorLiveStream) }
    cursor = next
    return Int(count)
  }

  /// The newest pose the run has told since the last call, without waiting.
  func newestPose() throws -> PoseRow? {
    var newest: PoseRow?
    while true {
      let count = try fill(2, &poseCursor, &poseRows)
      if count > 0 { newest = poseRows[count - 1] }
      if count < poseRows.count { return newest }
    }
  }

  /// The whole trail of the poses if it has changed since the last call.
  func changedTrail() throws -> [CGPoint]? {
    let count = try fill(3, &trailRevision, &trailRows)
    return count > 0 ? Array(trailRows[..<count]) : nil
  }

  /// The next part of the run's text, waiting for it; nil once it has ended.
  func read() throws -> Data? {
    var next = cursor
    let count = buffer.withUnsafeMutableBytes {
      readCall(handle, 1, cursor, $0.baseAddress!, UInt32($0.count), &next)
    }
    guard count >= 0 else { throw EngineRefusal(errorDescription: L.errorLiveStream) }
    cursor = next
    return count == 0 ? nil : Data(buffer[..<Int(count)])
  }
}
