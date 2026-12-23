// SPDX-License-Identifier: Apache-2.0
import Foundation
import simd

/// The mesh in the house frame, in robot-map cells, from the bottom row up.
/// See tools/diag/validate/truth_slice.py. Only an actual floor under a cell's
/// centre makes it free. An inferred floor can locate a wall in a void but
/// leaves the rest of the void unknown.
struct IdealScan: Sendable {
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

  /// Called from the per-plan background task. This entry point needs no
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
    guard let address = dlsym(lib, "s50_native_view_scan_v1") else { throw CocoaError(.executableLoad) }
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

/// One per loaded plan. Opening the comparison starts a single background
/// cut. Reopening it, or changing the map or appearance, reuses the result.
actor ComparisonScan {
  nonisolated let id = UUID()
  private var job: (model: URL, scan: Task<IdealScan, Error>)?

  func load(plan: FloorPlan, model: URL?, library: URL? = ViewRuntime.bundled) async throws -> IdealScan {
    guard let mesh = plan.mesh, let model else { throw CocoaError(.fileNoSuchFile) }
    if let job, job.model == model { return try await job.scan.value }
    guard let library else { throw CocoaError(.executableLoad) }
    let job = Task.detached(priority: .userInitiated) { [width = plan.width, height = plan.height, cell = plan.cell, grid = plan.grid] in
      try IdealScan.read(
        mesh: mesh, width: width, height: height, cell: cell, grid: grid,
        scannerHeight: Self.scannerHeight(in: model), library: library)
    }
    self.job = (model, job)
    return try await job.value
  }

  /// Before a run the physics ring is empty. Resolve the same process-wide
  /// choice as robot::resolve, so even the first cut uses the selected SDF.
  static func modelChoice(arguments: [String], environment: String?) -> String? {
    if let option = arguments.firstIndex(of: "--robot") {
      guard option + 1 < arguments.count else { return nil }
      return arguments[option + 1]
    }
    return environment.flatMap { $0.isEmpty ? nil : $0 }
  }

  static func modelURL(arguments: [String], environment: String?, robots: URL) -> URL? {
    let selected = modelChoice(arguments: arguments, environment: environment)
    if selected == nil && arguments.contains("--robot") { return nil }
    let choice = selected ?? "roborock_s50"
    let id = choice.lowercased().replacingOccurrences(of: "_", with: "-")
    for model in MechanicsModel.allCases {
      let name = switch model {
      case .s50: "roborock-s50"
      case .s6Pure: "roborock-s6-pure"
      case .mjstg1: "xiaomi-mijia-g1-mjstg1"
      }
      if id == name { return robots.appendingPathComponent(model.file + "/robot.sdf") }
    }
    return URL(fileURLWithPath: choice)
  }

  /// The scanner's nominal plane, as in truth_slice.py scanner_z. The model
  /// frame has its origin at the axle. Only row Z of Rz Ry Rx contributes.
  static func scannerHeight(in model: URL) throws -> Double {
    func pose(_ element: XMLElement) throws -> [Double] {
      guard let text = element.elements(forName: "pose").first?.stringValue else {
        return Array(repeating: 0, count: 6)
      }
      let values = text.split(whereSeparator: \.isWhitespace).prefix(6).compactMap { Double($0) }
      guard values.count == 6, values.allSatisfy(\.isFinite) else { throw CocoaError(.fileReadCorruptFile) }
      return values
    }
    let sdf = try XMLDocument(contentsOf: model)
    guard let sensor = try sdf.nodes(forXPath: "//link/sensor[@name='lds']").first as? XMLElement,
      let link = sensor.parent as? XMLElement else { throw CocoaError(.fileReadCorruptFile) }
    let p = try pose(link), s = try pose(sensor)
    let z = -sin(p[4]) * s[0] + cos(p[4]) * sin(p[3]) * s[1] + cos(p[4]) * cos(p[3]) * s[2]
    return p[2] + z
  }
}
