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
  /// A new telemetry file of the user's own; nil records where runs are recorded.
  var record: URL?
  /// The electrical channels of an emulated board too.
  var recordPower = false

  /// The bench samples this often, in virtual milliseconds.
  private static let benchSample = 20

  func configuration(pace: Double, record: RunRecording?) throws -> Data {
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
    if recordPower { json["record_power"] = true }
    json["record_descriptor"] = record?.telemetryDescriptor
    json["events_descriptor"] = record?.eventsDescriptor
    return try JSONSerialization.data(withJSONObject: json)
  }
}

/// A command of the robot's phone app that a run takes.
struct PhoneCommand: Decodable, Sendable, Identifiable {
  let id: String
  /// Its key in the string table.
  let title: String
}

/// Where a run stands, as every command replies.
struct SessionReply: Decodable, Sendable {
  let state: String
  /// Virtual time reached, in nanoseconds.
  let ns: UInt64
  /// Why the run failed.
  let error: String?
  let commands: [PhoneCommand]
  /// The channel of the run's MCU console.
  let mcuConsole: String?
  /// What the run's controls can do.
  let pace: Bool
  let step: Bool

  private enum CodingKeys: String, CodingKey {
    case state, ns, error, commands, pace, step
    case mcuConsole = "mcu_console"
  }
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
  case command(String)
  case drive(Double, Double)
  case place([Double])
  case part(String, Bool)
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
    case .command(let id): ["input": ["command": ["id": id]]]
    case .drive(let v, let w): ["input": ["drive": [v, w]]]
    case .place(let pose): ["input": ["place": pose]]
    case .part(let id, let fitted): ["input": ["part": ["id": id, "fitted": fitted] as [String: Any]]]
    case .console(let bytes):
      ["input": ["console": bytes.map { String(format: "%02X", $0) }.joined()]]
    }
  }
}

private struct EngineRefusal: LocalizedError {
  let errorDescription: String?
}

/// One run of the engine, through the functions of `session.h`. Commands come
/// from one thread at a time, but for a stop beside a start, `wait` and `read` from a thread of their own;
/// all may wait, so none is the main thread.
final class EngineSession: @unchecked Sendable {
  private typealias Write = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Open = @convention(c) (
    UnsafePointer<CChar>, UnsafeMutablePointer<OpaquePointer?>, Write, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias Command = @convention(c) (
    OpaquePointer, UnsafePointer<CChar>, Write, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias Wait = @convention(c) (OpaquePointer, UInt64, UnsafeMutablePointer<UInt64>) -> Int32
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
  private let waitCall: Wait
  private let readCall: Read
  private let closeCall: Close

  init(_ library: NativeRuntime, configuration: Data) throws {
    let open = try library.symbol("sweepersim_open_v1", as: Open.self)
    commandCall = try library.symbol("sweepersim_command_v1", as: Command.self)
    waitCall = try library.symbol("sweepersim_wait_v1", as: Wait.self)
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

  /// Wait until there may be something new; false once the run has ended and
  /// nothing has come since. `news` is 0 at first.
  func wait(_ news: inout UInt64) throws -> Bool {
    var now = news
    let status = waitCall(handle, news, &now)
    guard status >= 0 else { throw EngineRefusal(errorDescription: L.errorLiveStream) }
    news = now
    return status == 1
  }

  /// One read of `kind` after `cursor`, which moves on: how many rows are in
  /// `rows`, and how many of a history were lost before them.
  private func read<Row>(_ kind: UInt32, _ cursor: inout UInt64, _ rows: inout [Row]) throws -> (count: Int, lost: Int) {
    var next = cursor
    let count = rows.withUnsafeMutableBytes {
      readCall(handle, kind, cursor, $0.baseAddress!, UInt32($0.count / MemoryLayout<Row>.stride), &next)
    }
    guard count >= 0 else { throw EngineRefusal(errorDescription: L.errorLiveStream) }
    let lost = next >= cursor &+ UInt64(count) ? Int(next - cursor - UInt64(count)) : 0
    cursor = next
    return (Int(count), lost)
  }

  /// Every row of a history since the last call, a buffer at a time, and how
  /// many were lost. It ends where the history stood, more or less: a run that
  /// writes on does not hold the reader here.
  func history<Row>(_ kind: UInt32, _ cursor: inout UInt64, _ buffer: inout [Row], _ take: (ArraySlice<Row>) -> Void)
    throws -> Int
  {
    var lost = 0
    for _ in 0..<64 {
      let taken = try read(kind, &cursor, &buffer)
      lost += taken.lost
      if taken.count > 0 { take(buffer[..<taken.count]) }
      if taken.count < buffer.count { break }
    }
    return lost
  }

  /// What an append-only stream has beyond the cursor, read on while a read
  /// gives rows. `began` is true where the stream began anew, so that what was
  /// taken before is to be dropped.
  func stream<Row>(_ kind: UInt32, _ cursor: inout UInt64, _ buffer: inout [Row],
                   _ take: (ArraySlice<Row>, _ began: Bool) -> Void) throws {
    for _ in 0..<64 {
      let before = cursor
      let count = try read(kind, &cursor, &buffer).count
      let began = cursor != before &+ UInt64(count)
      if count > 0 || began { take(buffer[..<count], began) }
      if count == 0 { break }
    }
  }

  /// A latest state if it has changed since `revision`: its rows, none
  /// included; nil while it has not.
  func latest<Row>(_ kind: UInt32, _ revision: inout UInt64, _ buffer: inout [Row]) throws -> ArraySlice<Row>? {
    let before = revision
    let taken = try read(kind, &revision, &buffer)
    return revision == before ? nil : buffer[..<taken.count]
  }
}
