// SPDX-License-Identifier: Apache-2.0
import Darwin
import Foundation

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

/// The engine's library, loaded: the readers of what a run publishes, and the
/// symbols a session and a soft scene take.
final class NativeRuntime: @unchecked Sendable {
  private struct RuntimeError: LocalizedError {
    let message: String
    var errorDescription: String? { message }
  }

  private typealias OutputCallback = @convention(c) (
    UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int
  ) -> Void

  /// Rust borrows the callback and its user pointer only during a call.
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

  /// What the engine writes to the callback.
  private final class Collected: @unchecked Sendable {
    var data = Data()
  }

  private let library: UnsafeMutableRawPointer

  private init(library: UnsafeMutableRawPointer) {
    self.library = library
  }

  deinit { dlclose(library) }

  /// Pass the app bundle's `Frameworks/libsweepersim_engine.dylib`.
  static func open(library: URL) throws -> NativeRuntime {
    guard library.isFileURL else {
      throw RuntimeError(message: L.errorLibraryPath)
    }
    guard let handle = dlopen(library.path, RTLD_NOW | RTLD_LOCAL) else {
      let detail = dlerror().map { String(cString: $0) } ?? library.path
      throw RuntimeError(message: L.errorLibrary(detail: detail))
    }
    return NativeRuntime(library: handle)
  }

  func symbol<T>(_ name: String, as type: T.Type) throws -> T {
    _ = dlerror()
    guard let address = dlsym(library, name) else {
      let detail = dlerror().map { String(cString: $0) } ?? name
      throw RuntimeError(message: L.errorLibrary(detail: detail))
    }
    return unsafeBitCast(address, to: type)
  }

  /// Before a run, the selected scene uses the app's runtime. Opening a
  /// scene never starts a session or holds a second library open.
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

  /// The reader of the engine's true-state snapshot (`sweepersim_native_truth_v1`),
  /// which describes the newest simulation in this library. nil when the
  /// library has none; the scene then uses the POSE samples.
  func truthReader() -> TruthReader? {
    _ = dlerror()
    guard let address = dlsym(library, "sweepersim_native_truth_v1") else { return nil }
    return TruthReader(keepAlive: self, call: unsafeBitCast(address, to: TruthReader.Call.self))
  }

  /// nil when the library has none. Capture the previous run before start().
  func robotLiveReader() -> RobotLiveReader? {
    _ = dlerror()
    guard let address = dlsym(library, "sweepersim_native_robot_live_v1") else { return nil }
    return RobotLiveReader(keepAlive: self, call: unsafeBitCast(address, to: RobotLiveReader.Call.self))
  }

  /// Call before starting the session, while any published sample still
  /// belongs to the preceding run. nil when the library has none.
  func physicsReader(bench: Bool = false) -> PhysicsReader? {
    _ = dlerror()
    guard let address = dlsym(library, "sweepersim_native_physics_v1") else { return nil }
    let soft = dlsym(library, "sweepersim_native_soft_v1").map { unsafeBitCast($0, to: PhysicsReader.SoftCall.self) }
    return PhysicsReader(
      keepAlive: self, call: unsafeBitCast(address, to: PhysicsReader.Call.self), bench: bench, soft: soft)
  }
}
