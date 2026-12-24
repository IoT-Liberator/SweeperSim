// SPDX-License-Identifier: Apache-2.0
// Independent, synthetic reference for the portable Rust slice tests only.
import Foundation
import simd

extension ReferenceScan {
  private static let step = RobotMapGrid.cellMM / 1000
  private static let band = 0.03
  private typealias Point = SIMD3<Double>

  /// Read the engine's original mesh1 triangles, independently of the view
  /// mesh. Stream each layer and keep only floor risers for the second pass.
  static func reference(
    mesh: URL, width: Int, height: Int, cell: Double, grid: String, scannerHeight: Double
  ) throws -> Self {
    let invalid = CocoaError(.fileReadCorruptFile)
    var input = try String(contentsOf: mesh, encoding: .utf8)[...]
    func nextLine() -> Substring? {
      guard !input.isEmpty else { return nil }
      let line = input.prefix { !$0.isNewline }
      input = input[line.endIndex...].dropFirst()
      return line
    }
    let header = nextLine()?.split(whereSeparator: \.isWhitespace) ?? []
    guard header.count == 5, header[0] == "mesh1", Int(header[1]) == width, Int(header[2]) == height,
      Double(header[3]) == cell, header[4] == grid, width > 0, height > 0,
      width <= Int.max / height, width * height == grid.utf8.count, scannerHeight.isFinite
    else { throw invalid }

    func layer(_ visit: (Triangle) -> Void) throws {
      guard let line = nextLine(), let count = Int(line.trimmingCharacters(in: .whitespaces)), count >= 0
      else { throw invalid }
      for _ in 0..<count {
        try Task.checkCancellation()
        guard let line = nextLine() else { throw invalid }
        let xyz = line.split(whereSeparator: \.isWhitespace)
        guard xyz.count == 9 else { throw invalid }
        func point(_ i: Int) throws -> Point {
          guard let x = Double(xyz[i]), let y = Double(xyz[i + 1]), let z = Double(xyz[i + 2]),
            x.isFinite, y.isFinite, z.isFinite else { throw invalid }
          return Point(x, y, z)
        }
        try visit(Triangle(a: point(0), b: point(3), c: point(6)))
      }
    }

    // The usual scale is one. Cover a partial last cell without adding a
    // column or row for a single rounding error at an integral extent.
    let scale = cell / step
    guard let w = Int(exactly: ceil((Double(width) * scale).nextDown)),
      let h = Int(exactly: ceil((Double(height) * scale).nextDown)), w > 0, h > 0,
      w <= Int.max / h, w * h <= Int.max / MemoryLayout<Double>.stride
    else { throw invalid }
    var floor = [Double](repeating: -.infinity, count: w * h)
    var cells = [UInt8](repeating: RobotMapGrid.unknown, count: floor.count)
    var risers = [Triangle]()
    try layer { face in
      let a = face.a, b = face.b, c = face.c
      let normal = simd_cross(b - a, c - a)
      let length = simd_length(normal)
      if length == 0 || abs(normal.z) / length < 0.7 { risers.append(face) }

      // Highest surface at the cell centre, using barycentric coordinates.
      let den = (b.y - c.y) * (a.x - c.x) + (c.x - b.x) * (a.y - c.y)
      guard abs(den) >= 1e-12 else { return }
      let xs = face.columns(w, padding: 1)
      for j in face.rows(h, padding: 1) {
        let y = (Double(j) + 0.5) * step - c.y
        for i in xs {
          let x = (Double(i) + 0.5) * step - c.x
          let u = ((b.y - c.y) * x + (c.x - b.x) * y) / den
          let v = ((c.y - a.y) * x + (a.x - c.x) * y) / den
          let r = 1 - u - v
          guard u >= -1e-9, v >= -1e-9, r >= -1e-9 else { continue }
          let k = j * w + i
          floor[k] = max(floor[k], u * a.z + v * b.z + r * c.z)
          cells[k] = RobotMapGrid.free
        }
      }
    }
    try fillHeights(&floor, width: w)
    let low = floor.min()! + scannerHeight - band
    let high = floor.max()! + scannerHeight + band
    func occupy(_ face: Triangle) {
      let bottom = min(face.a.z, face.b.z, face.c.z), top = max(face.a.z, face.b.z, face.c.z)
      guard top >= low, bottom <= high else { return }
      let xs = face.columns(w)
      var previous = Double.nan
      var polygon = [Point]()
      for j in face.rows(h) {
        for i in xs {
          let k = j * w + i
          guard cells[k] != RobotMapGrid.wall else { continue }
          let z = floor[k] + scannerHeight
          guard top >= z - band, bottom <= z + band else { continue }
          if z != previous {
            polygon = face.clipped(at: z)
            previous = z
          }
          if meetsSquare(polygon, i, j) { cells[k] = RobotMapGrid.wall }
        }
      }
    }
    risers.forEach(occupy)
    try layer(occupy)  // Obstacles
    try layer(occupy)  // Trim
    while let line = nextLine() {
      guard line.allSatisfy(\.isWhitespace) else { throw invalid }
    }
    return Self(width: w, height: h, cell: step, scannerHeight: scannerHeight, cells: cells)
  }

  /// Multi-source breadth-first search. All four neighbours at distance d
  /// contribute before distance d+1 gets its turn. The higher source wins ties.
  private static func fillHeights(_ z: inout [Double], width: Int) throws {
    var queue = z.indices.filter { z[$0].isFinite }
    guard !queue.isEmpty else { throw CocoaError(.fileReadCorruptFile) }
    guard queue.count != z.count else { return }
    var distance = z.map { $0.isFinite ? 0 : -1 }
    var head = 0
    while head < queue.count {
      let k = queue[head], d = distance[k] + 1
      head += 1
      func visit(_ n: Int) {
        if distance[n] < 0 {
          distance[n] = d
          queue.append(n)
        }
        if distance[n] == d { z[n] = max(z[n], z[k]) }
      }
      if k >= width { visit(k - width) }
      if k + width < z.count { visit(k + width) }
      if k % width > 0 { visit(k - 1) }
      if k % width < width - 1 { visit(k + 1) }
    }
  }

  private struct Triangle {
    let a, b, c: Point

    /// Clamp in cell units before converting off-scene coordinates to indices.
    private func range(_ x: Double, _ y: Double, _ z: Double, _ limit: Int, _ padding: Int) -> Range<Int> {
      func index(_ v: Double) -> Int { Int(min(Double(limit), max(0, v))) }
      let lo = index(floor(min(x, y, z) / step) - Double(padding))
      let hi = index(floor(max(x, y, z) / step) + Double(1 + padding))
      return lo..<hi
    }
    func columns(_ width: Int, padding: Int = 0) -> Range<Int> { range(a.x, b.x, c.x, width, padding) }
    func rows(_ height: Int, padding: Int = 0) -> Range<Int> { range(a.y, b.y, c.y, height, padding) }

    /// Intersect with both horizontal planes before testing in plan. A
    /// diagonal face may cross the band in only a small part of its footprint.
    func clipped(at z: Double) -> [Point] {
      var polygon = [a, b, c]
      for (sign, bound) in [(1.0, z - band), (-1.0, -(z + band))] {
        var result = [Point]()
        for i in polygon.indices {
          let p = polygon[i], q = polygon[(i + 1) % polygon.count]
          let dp = sign * p.z - bound, dq = sign * q.z - bound
          if dp >= 0 { result.append(p) }
          if (dp > 0 && dq < 0) || (dp < 0 && dq > 0) {
            result.append(p + (dp / (dp - dq)) * (q - p))
          }
        }
        polygon = result
      }
      return polygon
    }
  }

  /// Separating axes of the cell and clipped polygon. Touching a boundary
  /// counts, including for a vertical face projected to a line or a point.
  private static func meetsSquare(_ polygon: [Point], _ i: Int, _ j: Int) -> Bool {
    guard !polygon.isEmpty else { return false }
    let x0 = Double(i) * step, x1 = Double(i + 1) * step
    let y0 = Double(j) * step, y1 = Double(j + 1) * step
    if polygon.allSatisfy({ $0.x < x0 }) || polygon.allSatisfy({ $0.x > x1 })
      || polygon.allSatisfy({ $0.y < y0 }) || polygon.allSatisfy({ $0.y > y1 }) { return false }
    for k in polygon.indices {
      let p = polygon[k], q = polygon[(k + 1) % polygon.count]
      let nx = q.y - p.y, ny = p.x - q.x
      let lo = nx * (nx < 0 ? x1 : x0) + ny * (ny < 0 ? y1 : y0)
      let hi = nx * (nx < 0 ? x0 : x1) + ny * (ny < 0 ? y0 : y1)
      if polygon.allSatisfy({ nx * $0.x + ny * $0.y < lo })
        || polygon.allSatisfy({ nx * $0.x + ny * $0.y > hi }) { return false }
    }
    return true
  }
}
