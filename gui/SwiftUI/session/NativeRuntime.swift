// SPDX-License-Identifier: Apache-2.0
import Darwin
import Foundation

/// One in-process simulator run. The worker thread retains the runtime until
/// Rust returns, so dropping the UI's reference cannot unload a running library.
/// Holds off App Nap while a simulation keeps virtual time against the wall
/// clock. A napping app has every thread at idle priority as soon as its
/// window is covered, and a run in it falls to a fraction of real time.
final class Awake {
  private var activity: NSObjectProtocol?

  func hold(_ wanted: Bool) {
    if wanted, activity == nil {
      activity = ProcessInfo.processInfo.beginActivity(
        options: [.userInitiatedAllowingIdleSystemSleep, .latencyCritical],
        reason: L.speedAwakeReason)
    } else if !wanted, let held = activity {
      ProcessInfo.processInfo.endActivity(held)
      activity = nil
    }
  }

  deinit { hold(false) }
}

final class NativeRuntime: @unchecked Sendable {
  /// A per-processor replacement for an S50 board. SIL is a different ABI.
  enum Processor: Equatable, Sendable {
    case image(URL)
    case library(URL)

    var file: URL {
      switch self { case .image(let url), .library(let url): return url }
    }
    var local: Bool { if case .library = self { return true }; return false }
  }

  struct Board: Sendable {
    var root: String
    var kernel: String?
    var firmware: String
    var sceneCommand: String
    var unicornLibrary: String
    var shimDirectory: String
    /// Virtual seconds; zero runs until stopped.
    var seconds = 0.0
    /// Press Start/Clean at 120 s, as the unattended checks do.
    var autoClean = false
    var ap: Processor?
    var mcu: Processor?
    var robot: String?
    /// The robot's "Map saving" setting on its fresh data partition.
    var mapSaving = false
    /// Boots the Linux processor in place of the boot directory.
    var linuxImage: String?
  }

  /// A firmware library and the processor slot it fills, or `all`.
  struct Library: Sendable, Equatable {
    var slot: String
    var path: String
  }

  enum Job: Sendable {
    case board(Board)
    /// Firmware libraries on this computer, without an emulated board.
    case firmware([Library], sceneCommand: String, seconds: Double, robot: String?)
    /// The MCU alone, driven one command at a time: each command sent is
    /// answered by one line of JSON state.
    case bench(image: Data, ramKiB: Int, robot: String?)
  }

  private struct RuntimeError: LocalizedError {
    let message: String
    var errorDescription: String? { message }
  }

  private typealias Create = @convention(c) () -> OpaquePointer?
  private typealias Record = @convention(c) (OpaquePointer, Int32) -> Int32
  private typealias Send = @convention(c) (
    OpaquePointer, UnsafePointer<UInt8>?, Int
  ) -> Int32
  private typealias OutputCallback = @convention(c) (
    UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int
  ) -> Void
  private typealias RunBoard = @convention(c) (
    OpaquePointer,
    UnsafePointer<CChar>, UnsafePointer<CChar>?, UnsafePointer<CChar>,
    UnsafePointer<CChar>, UnsafePointer<CChar>, UnsafePointer<CChar>,
    Double, Int32, OutputCallback, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias SetText = @convention(c) (OpaquePointer, UnsafePointer<CChar>?) -> Int32
  private typealias SelectMapSaving = @convention(c) (OpaquePointer, UInt32) -> Int32
  private typealias SelectProcessor = @convention(c) (
    OpaquePointer, UInt32, UInt32, UnsafePointer<CChar>
  ) -> Int32
  private typealias RunFirmware = @convention(c) (
    OpaquePointer, UnsafePointer<UnsafePointer<CChar>?>, UnsafePointer<UnsafePointer<CChar>?>, UInt32,
    UnsafePointer<CChar>, Double, OutputCallback, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias RunBench = @convention(c) (
    OpaquePointer, UnsafePointer<UInt8>?, Int, UInt32, OutputCallback, UnsafeMutableRawPointer?
  ) -> Int32
  private typealias Free = @convention(c) (OpaquePointer) -> Void
  private typealias SceneCommand = @convention(c) (
    UnsafePointer<CChar>, OutputCallback, UnsafeMutableRawPointer?
  ) -> Int32

  /// Rust borrows the callback and its user pointer only during a run.
  private final class Output: Sendable {
    let deliver: @Sendable (Data) -> Void

    init(_ deliver: @escaping @Sendable (Data) -> Void) {
      self.deliver = deliver
    }
  }

  private static let forwardOutput: OutputCallback = { user, bytes, count in
    guard let user, let bytes, count > 0 else { return }
    let output = Unmanaged<Output>.fromOpaque(user).takeUnretainedValue()
    // The native buffer is only valid for the duration of this callback.
    output.deliver(Data(bytes: bytes, count: count))
  }

  /// Longest command the runtime accepts, line ending excluded.
  static let commandLimit = 4096
  /// A bench's `lidar` command carries a whole occupancy grid.
  static let sceneLimit = 16 * 1024 * 1024

  private let library: UnsafeMutableRawPointer
  private let sendCommand: Send
  private let runBoard: RunBoard
  private let runFirmware: RunFirmware
  private let runBench: RunBench
  private let freeContext: Free
  private let lock = NSLock()
  private var context: OpaquePointer?
  private var started = false
  private var stopping = false

  private init(
    library: UnsafeMutableRawPointer, context: OpaquePointer,
    send: @escaping Send, board: @escaping RunBoard, firmware: @escaping RunFirmware,
    bench: @escaping RunBench, free: @escaping Free
  ) {
    self.library = library
    self.context = context
    self.sendCommand = send
    self.runBoard = board
    self.runFirmware = firmware
    self.runBench = bench
    self.freeContext = free
  }

  /// What the engine writes while it builds a scene command.
  private final class Collected: @unchecked Sendable {
    var data = Data()
  }

  /// Before a run, the selected scene uses the app's runtime. Opening a
  /// plan never starts a session or holds a second library open.
  struct SoftPreview: Sendable {
    static let capacity = 32_768
    let file: URL
    let triangles: [Float]
    private let xml: Version?
    private let runtime: Version?

    // Stat afresh on attachment. A replacement can preserve the timestamp,
    // and a different runtime must always load its own geometry.
    private struct Version: Equatable, Sendable {
      let device: dev_t
      let inode: ino_t
      let seconds: Int
      let nanoseconds: Int

      init?(_ path: UnsafePointer<CChar>) {
        var info = stat()
        guard stat(path, &info) == 0 else { return nil }
        device = info.st_dev
        inode = info.st_ino
        seconds = info.st_mtimespec.tv_sec
        nanoseconds = info.st_mtimespec.tv_nsec
      }

      static func image(_ handle: UnsafeMutableRawPointer) -> Self? {
        var info = Dl_info()
        guard let symbol = dlsym(handle, "sweepersim_native_soft_preview_v1"),
          dladdr(symbol, &info) != 0, let path = info.dli_fname else { return nil }
        return Self(path)
      }
    }

    fileprivate func matches(_ handle: UnsafeMutableRawPointer) -> Bool {
      guard let xml, let runtime else { return false }
      return xml == Version(file.path) && runtime == Version.image(handle)
    }

    init(library url: URL, file: URL) throws {
      guard url.isFileURL, let handle = dlopen(url.path, RTLD_NOW | RTLD_LOCAL) else {
        throw RuntimeError(message: L.errorLibrary(detail: "\(file.path): \(url.path)"))
      }
      defer { dlclose(handle) }
      xml = Version(file.path)
      runtime = Version.image(handle)
      triangles = try NativeRuntime.preview(in: handle, file: file)
      self.file = file
    }
  }

  private typealias Preview = @convention(c) (
    UnsafePointer<CChar>, UnsafeMutablePointer<Float>?, UInt32, OutputCallback, UnsafeMutableRawPointer?
  ) -> Int32

  /// No session or worker. The same Rust loader reports XML errors in the
  /// scene picker and in the simulation. A soft scene needs both symbols.
  private static func preview(in handle: UnsafeMutableRawPointer, file: URL) throws -> [Float] {
    guard let address = dlsym(handle, "sweepersim_native_soft_preview_v1"),
      dlsym(handle, "sweepersim_native_soft_v1") != nil
    else { throw RuntimeError(message: L.errorSoftBodies(detail: file.path)) }
    let call = unsafeBitCast(address, to: Preview.self)
    let collected = Collected()
    let output = Output { data in collected.data.append(data) }
    var data = Array(repeating: Float(0), count: SoftPreview.capacity * 10)
    let count = withExtendedLifetime(output) {
      file.path.withCString { path in
        data.withUnsafeMutableBufferPointer {
          call(path, $0.baseAddress, UInt32($0.count / 10), forwardOutput, Unmanaged.passUnretained(output).toOpaque())
        }
      }
    }
    guard count > 0 && count <= SoftPreview.capacity else {
      let text = String(decoding: collected.data, as: UTF8.self)
      throw RuntimeError(message: text.isEmpty ? L.errorSoftBodies(detail: "\(file.path), \(count)") : text)
    }
    return Array(data.prefix(Int(count) * 10))
  }

  /// Reuse the scene loader's triangles only for unchanged inputs. A miss
  /// goes through the session's own library before the first live frame.
  func softPreview(_ preview: SoftPreview) throws -> [Float] {
    if preview.matches(library) { return preview.triangles }
    return try Self.preview(in: library, file: preview.file)
  }

  /// The `lidar …` command the engine builds for a scene file, with the
  /// geometry the file names (`sweepersim_native_scene_command_v1` in the runtime
  /// library). The app never composes the command itself; for a start pose of
  /// its own it replaces the pose words, see `placing(_:at:)`.
  static func sceneCommand(library: URL, scene: URL) throws -> String {
    guard library.isFileURL, let handle = dlopen(library.path, RTLD_NOW | RTLD_LOCAL) else {
      let detail = dlerror().map { String(cString: $0) } ?? library.path
      throw RuntimeError(message: L.errorLibrary(detail: detail))
    }
    defer { dlclose(handle) }
    _ = dlerror()
    guard let address = dlsym(handle, "sweepersim_native_scene_command_v1") else {
      throw RuntimeError(
        message: L.errorEngineOld)
    }
    let build = unsafeBitCast(address, to: SceneCommand.self)
    let collected = Collected()
    let output = Output { data in collected.data.append(data) }
    let status = withExtendedLifetime(output) {
      scene.path.withCString { path in
        build(path, Self.forwardOutput, Unmanaged.passUnretained(output).toOpaque())
      }
    }
    let text = String(decoding: collected.data, as: UTF8.self)
    guard status == 0 else {
      throw RuntimeError(message: text.isEmpty ? L.errorSceneUnreadable(file: scene.lastPathComponent) : text)
    }
    return text
  }

  /// `command` with the robot placed at `pose`, `[x, y, yaw]` in scene metres
  /// and radians, instead of the scene's own start: its words 4 to 6, as the
  /// engine's sessions do with a chosen start. The geometry words stay last.
  static func placing(_ command: String, at pose: [Double]) -> String {
    var words = command.split(separator: " ", omittingEmptySubsequences: false).map(String.init)
    guard words.count >= 8, words[0] == "lidar", pose.count == 3 else { return command }
    for i in 0..<3 { words[4 + i] = String(pose[i]) }
    return words.joined(separator: " ")
  }

  /// Pass the app bundle's `Frameworks/libsweepersim_engine.dylib`.
  static func open(library: URL) throws -> NativeRuntime {
    guard library.isFileURL else {
      throw RuntimeError(message: L.errorLibraryPath)
    }
    guard let handle = dlopen(library.path, RTLD_NOW | RTLD_LOCAL) else {
      let detail = dlerror().map { String(cString: $0) } ?? library.path
      throw RuntimeError(message: L.errorLibrary(detail: detail))
    }

    func symbol<T>(_ name: String, as type: T.Type) throws -> T {
      _ = dlerror()
      guard let address = dlsym(handle, name) else {
        let detail = dlerror().map { String(cString: $0) } ?? name
        throw RuntimeError(message: L.errorLibrary(detail: detail))
      }
      return unsafeBitCast(address, to: type)
    }

    do {
      let create = try symbol("sweepersim_native_create_v1", as: Create.self)
      let send = try symbol("sweepersim_native_send_v1", as: Send.self)
      let board = try symbol("sweepersim_native_run_oem_v1", as: RunBoard.self)
      let firmware = try symbol("sweepersim_native_run_firmware_v1", as: RunFirmware.self)
      let bench = try symbol("sweepersim_native_run_bench_v1", as: RunBench.self)
      let free = try symbol("sweepersim_native_free_v1", as: Free.self)
      guard let context = create() else {
        throw RuntimeError(message: L.errorCannotStart)
      }
      return NativeRuntime(
        library: handle, context: context, send: send, board: board, firmware: firmware,
        bench: bench, free: free)
    } catch {
      dlclose(handle)
      throw error
    }
  }

  deinit {
    // An unstarted session still owns its context. A started session has a
    // strong worker reference until all native calls and cleanup have ended.
    if let context { freeContext(context) }
    dlclose(library)
  }

  /// The reader of the engine's true-state snapshot (`sweepersim_native_truth_v1`),
  /// which describes the newest simulation in this library. nil when the
  /// library predates it; the scene then uses the POSE samples.
  func truthReader() -> TruthReader? {
    _ = dlerror()
    guard let address = dlsym(library, "sweepersim_native_truth_v1") else { return nil }
    return TruthReader(keepAlive: self, call: unsafeBitCast(address, to: TruthReader.Call.self))
  }

  /// Optional on older libraries. Capture the previous run before start().
  func robotLiveReader() -> RobotLiveReader? {
    _ = dlerror()
    guard let address = dlsym(library, "sweepersim_native_robot_live_v1") else { return nil }
    return RobotLiveReader(keepAlive: self, call: unsafeBitCast(address, to: RobotLiveReader.Call.self))
  }

  /// Call before starting the session, while any published sample still
  /// belongs to the preceding run. Older libraries offer neither view.
  func physicsReader(bench: Bool = false) -> PhysicsReader? {
    _ = dlerror()
    guard let address = dlsym(library, "sweepersim_native_physics_v1") else { return nil }
    let soft = dlsym(library, "sweepersim_native_soft_v1").map { unsafeBitCast($0, to: PhysicsReader.SoftCall.self) }
    return PhysicsReader(
      keepAlive: self, call: unsafeBitCast(address, to: PhysicsReader.Call.self), bench: bench, soft: soft)
  }

  /// Older runtimes continue with just the text archive. A recorder borrows
  /// this descriptor for the call, then owns its duplicate until shutdown.
  var canRecordTelemetry: Bool { dlsym(library, "sweepersim_native_record_v1") != nil }
  func recordTelemetry(descriptor: Int32) throws {
    guard let address = dlsym(library, "sweepersim_native_record_v1") else { throw CocoaError(.executableLink) }
    let record = unsafeBitCast(address, to: Record.self)
    lock.lock()
    defer { lock.unlock() }
    guard !started, let context else {
      throw RuntimeError(message: L.errorTelemetryLate)
    }
    let status = record(context, descriptor)
    guard status == 0 else {
      throw RuntimeError(message: L.errorRecording(status: "\(status)"))
    }
  }

  /// A session is single-use. Both callbacks run on the simulation thread;
  /// output is forwarded directly, without a queue or UI dependencies.
  @discardableResult
  func start(
    _ job: Job,
    initialCommands: [String] = [],
    onData: @escaping @Sendable (Data) -> Void,
    onExit: @escaping @Sendable (Int32) -> Void
  ) -> Bool {
    lock.lock()
    guard !started, context != nil else {
      lock.unlock()
      return false
    }
    started = true
    lock.unlock()

    // Populate the one-shot inbox before execute() can acquire the lock
    // or advance past the first sensor events.
    for command in initialCommands {
      guard send(command) else { return false }
    }
    let thread = Thread { [self] in
      // A robot run paces itself from start to stop. The bench is told when
      // to run, so its session holds the app awake only then.
      let awake = Awake()
      if case .bench = job {} else { awake.hold(true) }
      let status = execute(job, output: Output(onData))
      awake.hold(false)
      onExit(status)
    }
    switch job {
    case .board: thread.name = "sweepersim-allwinner-r16"
    case .firmware: thread.name = "sweepersim-firmware"
    case .bench: thread.name = "sweepersim-bench"
    }
    thread.qualityOfService = .userInitiated
    // The guest kernel and the MCU boot run deep in generated code.
    thread.stackSize = 16 << 20
    thread.start()
    return true
  }

  /// The SDF of the emulated board and of the bench.
  private func selectBoardRobot(
    _ robot: String, context: OpaquePointer, output: Output, error: String
  ) -> Int32 {
    guard let address = dlsym(library, "sweepersim_native_board_robot_v1") else {
      output.deliver(Data("\(error) This runtime lacks board model selection.\n".utf8))
      return -1
    }
    let select = unsafeBitCast(address, to: SetText.self)
    let rc = robot.withCString { select(context, $0) }
    if rc != 0 {
      let why = rc == 1 ? "This robot's board cannot be emulated." : "The runtime did not take this robot."
      output.deliver(Data("\(error) \(why)\n".utf8))
    }
    return rc
  }

  private func execute(_ job: Job, output: Output) -> Int32 {
    lock.lock()
    guard let context else {
      lock.unlock()
      return -1
    }
    lock.unlock()

    // Never hold the control lock across the synchronous native run.
    let status = withExtendedLifetime(output) {
      let user = Unmanaged.passUnretained(output).toOpaque()
      switch job {
      case .board(let board):
        if let robot = board.robot {
          let rc = selectBoardRobot(robot, context: context, output: output, error: "R16_NATIVE_ERROR")
          guard rc == 0 else { return rc }
        }
        if let image = board.linuxImage {
          guard let address = dlsym(library, "sweepersim_native_board_flash_v1") else {
            output.deliver(Data("R16_NATIVE_ERROR This runtime cannot boot a flash image.\n".utf8))
            return Int32(-1)
          }
          let select = unsafeBitCast(address, to: SetText.self)
          let rc = image.withCString { select(context, $0) }
          guard rc == 0 else { return rc }
        }
        if board.mapSaving {
          guard let address = dlsym(library, "sweepersim_native_board_map_saving_v1") else {
            output.deliver(Data("R16_NATIVE_ERROR This runtime lacks the Map saving setting.\n".utf8))
            return Int32(-1)
          }
          let rc = unsafeBitCast(address, to: SelectMapSaving.self)(context, 1)
          guard rc == 0 else { return rc }
        }
        for (role, slot) in [(UInt32(1), board.mcu), (UInt32(2), board.ap)] {
          guard let slot else { continue }
          guard let address = dlsym(library, "sweepersim_native_processor_v1") else {
            output.deliver(Data("R16_NATIVE_ERROR This runtime lacks per-processor selection.\n".utf8))
            return Int32(-1)
          }
          let select = unsafeBitCast(address, to: SelectProcessor.self)
          let rc = slot.file.path.withCString { select(context, role, slot.local ? 2 : 1, $0) }
          guard rc == 0 else { return rc }
        }
        return board.root.withCString { root in
          withOptionalCString(board.kernel) { kernel in
            board.firmware.withCString { firmware in
              board.sceneCommand.withCString { scene in
                board.unicornLibrary.withCString { unicorn in
                  board.shimDirectory.withCString { shims in
                    runBoard(
                      context, root, kernel, firmware, scene, unicorn, shims,
                      board.seconds, board.autoClean ? 1 : 0, Self.forwardOutput, user)
                  }
                }
              }
            }
          }
        }
      case .firmware(let libraries, let sceneCommand, let seconds, let robot):
        if let robot {
          guard let address = dlsym(library, "sweepersim_native_firmware_robot_v1") else { return Int32(-1) }
          let select = unsafeBitCast(address, to: SetText.self)
          let rc = robot.withCString { select(context, $0) }
          guard rc == 0 else { return rc }
        }
        let slots = libraries.map { strdup($0.slot) }
        let paths = libraries.map { strdup($0.path) }
        defer { (slots + paths).forEach { free($0) } }
        return sceneCommand.withCString { scene in
          slots.map { UnsafePointer($0) }.withUnsafeBufferPointer { slots in
            paths.map { UnsafePointer($0) }.withUnsafeBufferPointer { paths in
              runFirmware(
                context, slots.baseAddress!, paths.baseAddress!, UInt32(libraries.count), scene, seconds,
                Self.forwardOutput, user)
            }
          }
        }
      case .bench(let image, let ramKiB, let robot):
        if let robot {
          let rc = selectBoardRobot(robot, context: context, output: output, error: "BENCH_ERROR")
          guard rc == 0 else { return rc }
        }
        // Rust copies the image before it boots.
        return image.withUnsafeBytes { bytes in
          runBench(
            context, bytes.bindMemory(to: UInt8.self).baseAddress, bytes.count,
            UInt32(clamping: ramKiB), Self.forwardOutput, user)
        }
      }
    }

    // Wait for any in-flight send, then retire the pointer before freeing it.
    // Subsequent controls fail immediately, including those from onExit.
    lock.lock()
    self.context = nil
    lock.unlock()
    freeContext(context)
    return status
  }

  private func withOptionalCString<Result>(
    _ value: String?, _ body: (UnsafePointer<CChar>?) -> Result
  ) -> Result {
    guard let value else { return body(nil) }
    return value.withCString { body($0) }
  }

  /// The control channel is bounded and never blocks. A rejected command was
  /// not queued; the caller decides whether to retry it.
  @discardableResult
  func send(_ command: String) -> Bool {
    let limit = command.hasPrefix("lidar ") ? Self.sceneLimit : Self.commandLimit
    let bytes = Array(command.utf8.prefix(limit + 1))
    guard !bytes.isEmpty, bytes.count <= limit, !bytes.contains(0) else {
      return false
    }
    guard lock.try() else { return false }
    defer { lock.unlock() }
    guard started, !stopping, let context else { return false }
    let accepted = bytes.withUnsafeBufferPointer { buffer in
      sendCommand(context, buffer.baseAddress, buffer.count) == 0
    }
    if accepted && command == "quit" { stopping = true }
    return accepted
  }

  /// A rejected quit can be retried if the control channel was full.
  @discardableResult
  func requestStop() -> Bool {
    send("quit")
  }
}
