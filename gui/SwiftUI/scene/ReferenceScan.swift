// SPDX-License-Identifier: Apache-2.0
import Foundation
import simd

/// The mesh in the scene frame, in robot-map cells, from the bottom row up.
/// See tools/evaluate/true_map.py. Only an actual floor under a cell's
/// centre makes it free. An inferred floor can locate a wall in a void but
/// leaves the rest of the void unknown.
struct ReferenceScan: Sendable {
  let width, height: Int
  let cell, scannerHeight: Double
  let cells: [UInt8]

  private struct Info {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var width: UInt32 = 0, height: UInt32 = 0
    var cell = 0.0, scanner = 0.0
  }
  private typealias Scan = @convention(c) (UnsafePointer<CChar>, UInt32, UInt32, Double,
    UnsafePointer<CChar>, Double, UnsafeMutableRawPointer, UnsafeMutablePointer<UInt8>?, UInt32) -> Int32

  /// Called from the per-scene background task. This entry point needs no
  /// session or view handle and has no access to the live simulation.
  static func read(mesh: URL, width: Int, height: Int, cell: Double, grid: String,
                   scannerHeight: Double, library: URL) throws -> Self {
    try Task.checkCancellation()
    guard mesh.isFileURL, let w = UInt32(exactly: width), let h = UInt32(exactly: height),
          !grid.utf8.contains(0), !mesh.path.utf8.contains(0)
    else { throw CocoaError(.fileReadCorruptFile) }
    guard library.isFileURL, let lib = dlopen(library.path, RTLD_LOCAL | RTLD_NOW)
    else { throw CocoaError(.executableLoad) }
    defer { dlclose(lib) }
    guard let address = dlsym(lib, "sweepersim_native_view_scan_v1") else { throw CocoaError(.executableLoad) }
    let scan = unsafeBitCast(address, to: Scan.self)
    return try mesh.path.withCString { path in
      try grid.withCString { text in
        var info = Info()
        let count = scan(path, w, h, cell, text, scannerHeight, &info, nil, 0)
        guard count > 0, info.abi == 1, info.size == MemoryLayout<Info>.stride,
              UInt64(info.width) * UInt64(info.height) == UInt64(count)
        else { throw CocoaError(.fileReadCorruptFile) }
        try Task.checkCancellation()
        var cells = [UInt8](repeating: 0, count: Int(count))
        let filled = scan(path, w, h, cell, text, scannerHeight, &info, &cells, UInt32(count))
        guard filled == count, info.abi == 1, info.size == MemoryLayout<Info>.stride,
              UInt64(info.width) * UInt64(info.height) == UInt64(count),
              info.cell.isFinite, info.cell > 0, info.scanner.isFinite
        else { throw CocoaError(.fileReadCorruptFile) }
        try Task.checkCancellation()
        return Self(width: Int(info.width), height: Int(info.height), cell: info.cell,
                    scannerHeight: info.scanner, cells: cells)
      }
    }
  }
}

/// One per loaded scene. Opening the comparison starts a single background
/// cut. Reopening it, or changing the map or appearance, reuses the result.
actor ReferenceScanCache {
  nonisolated let id = UUID()
  private var job: (height: Double, scan: Task<ReferenceScan, Error>)?

  func load(sceneFile: SceneFile, scannerHeight: Double?, library: URL? = ViewRuntime.bundled) async throws -> ReferenceScan {
    guard let mesh = sceneFile.mesh, let scannerHeight else { throw CocoaError(.fileNoSuchFile) }
    if let job, job.height == scannerHeight { return try await job.scan.value }
    guard let library else { throw CocoaError(.executableLoad) }
    let job = Task.detached(priority: .userInitiated) { [width = sceneFile.width, height = sceneFile.height, cell = sceneFile.cell, grid = sceneFile.grid] in
      try ReferenceScan.read(
        mesh: mesh, width: width, height: height, cell: cell, grid: grid,
        scannerHeight: scannerHeight, library: library)
    }
    self.job = (scannerHeight, job)
    return try await job.value
  }
}
