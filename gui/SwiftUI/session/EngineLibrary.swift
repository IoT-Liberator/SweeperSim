// SPDX-License-Identifier: Apache-2.0
//! The app's library, which holds the engine: how it is loaded, and what is
//! asked of it without a run or a handle.
import Darwin
import Foundation

/// The app's own libraries, each opened once by path and never closed. A
/// firmware library that hangs while it loads holds the system's loader for
/// good, and whoever asks it to open or close anything after that waits with it.
enum EngineLibrary {
  private static let lock = NSLock()
  nonisolated(unsafe) private static var held = [String: UnsafeMutableRawPointer]()

  /// The handle of the library at `url`; nil if the loader refuses it.
  static func handle(_ url: URL) -> UnsafeMutableRawPointer? {
    guard url.isFileURL else { return nil }
    if let handle = lock.withLock({ held[url.path] }) { return handle }
    guard let handle = dlopen(url.path, RTLD_NOW | RTLD_LOCAL) else { return nil }
    lock.withLock { held[url.path] = handle }
    return handle
  }

  /// The address of `name` in the library at `url`; nil if either is not there.
  static func address(_ name: String, in url: URL) -> UnsafeMutableRawPointer? {
    handle(url).flatMap { dlsym($0, name) }
  }

  /// The function `name` of the library at `url`, taken as `T`.
  static func symbol<T>(_ name: String, in url: URL, as _: T.Type = T.self) -> T? {
    address(name, in: url).map { unsafeBitCast($0, to: T.self) }
  }

  /// Ends the app at once, without exit handlers, if a firmware library never
  /// finished loading: those would wait for the system's loader. What is being
  /// recorded has to be closed before.
  static func leaveIfStuck(_ url: URL) {
    typealias Leave = @convention(c) (Int32) -> Void
    symbol("sweepersim_leave_if_library_stuck_v1", in: url, as: Leave.self)?(0)
  }
}

/// The soft bodies of a scene as they rest, loaded before any run.
struct SoftPreview: Sendable {
  static let capacity = 32_768
  let file: URL
  let triangles: [Float]

  private typealias Output = @convention(c) (UnsafeMutableRawPointer?, UnsafePointer<UInt8>?, Int) -> Void
  private typealias Preview = @convention(c) (
    UnsafePointer<CChar>, UnsafeMutablePointer<Float>?, UInt32, Output, UnsafeMutableRawPointer?
  ) -> Int32

  /// No session or worker. The same Rust loader reports XML errors in the
  /// scene picker and in the simulation.
  init(library: URL, file: URL) throws {
    guard let preview = EngineLibrary.symbol("sweepersim_native_soft_preview_v1", in: library, as: Preview.self)
    else { throw AppRefusal(L.errorSoftBodies(detail: file.path)) }
    var refusal = Data()
    var data = Array(repeating: Float(0), count: Self.capacity * 10)
    let count = withUnsafeMutablePointer(to: &refusal) { refusal in
      file.path.withCString { path in
        data.withUnsafeMutableBufferPointer {
          preview(path, $0.baseAddress, UInt32($0.count / 10), { user, bytes, count in
            guard let bytes, count > 0 else { return }
            user?.assumingMemoryBound(to: Data.self).pointee.append(bytes, count: count)
          }, refusal)
        }
      }
    }
    guard count > 0 && count <= Self.capacity else {
      let text = String(decoding: refusal, as: UTF8.self)
      throw AppRefusal(text.isEmpty ? L.errorSoftBodies(detail: "\(file.path), \(count)") : text)
    }
    self.file = file
    triangles = Array(data.prefix(Int(count) * 10))
  }
}
