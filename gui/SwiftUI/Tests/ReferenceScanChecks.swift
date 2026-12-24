// SPDX-License-Identifier: Apache-2.0
import Foundation

extension SessionChecks {
  static func checkReferenceScan(runtime: URL? = nil) throws {
    let url = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    defer { try? FileManager.default.removeItem(at: url) }

    // Two triangles per face. A zero-height box supplies just the floor.
    func box(_ x: ClosedRange<Double>, _ y: ClosedRange<Double>, _ z: ClosedRange<Double>) -> [[Double]] {
      let corners = [z.lowerBound, z.upperBound].flatMap { h in
        [[x.lowerBound, y.lowerBound, h], [x.upperBound, y.lowerBound, h],
         [x.upperBound, y.upperBound, h], [x.lowerBound, y.upperBound, h]]
      }
      var faces = [[0, 1, 2, 3]]
      if z.lowerBound < z.upperBound {
        faces += [[4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]
      }
      return faces.flatMap { face -> [[Double]] in
        let p = face.map { corners[$0] }
        return [p[0] + p[1] + p[2], p[0] + p[2] + p[3]]
      }
    }
    func scan(
      _ width: Int, _ height: Int, cell: Double = 0.05, scanner: Double = 0.088,
      floor: [[Double]], objects: [[Double]], trim: [[Double]] = []
    ) throws -> ReferenceScan {
      let grid = String(repeating: ".", count: width * height)
      var lines = ["mesh1 \(width) \(height) \(cell) \(grid)"]
      for layer in [floor, objects, trim] {
        lines.append(String(layer.count))
        for face in layer { lines.append(face.map { String($0) }.joined(separator: " ")) }
      }
      try Data(lines.joined(separator: "\n").utf8).write(to: url)
      guard let runtime else {
        return try ReferenceScan.reference(
          mesh: url, width: width, height: height, cell: cell, grid: grid, scannerHeight: scanner)
      }
      let result = try ReferenceScan.read(
        mesh: url, width: width, height: height, cell: cell, grid: grid, scannerHeight: scanner, library: runtime)
      let reference = try ReferenceScan.reference(
        mesh: url, width: width, height: height, cell: cell, grid: grid, scannerHeight: scanner)
      precondition(result.width == reference.width && result.height == reference.height)
      precondition(result.cell == reference.cell && result.scannerHeight == reference.scannerHeight)
      precondition(result.cells == reference.cells)
      return result
    }
    func check(_ scan: ReferenceScan, _ rows: [String]) {
      precondition(scan.width == rows[0].count && scan.height == rows.count && scan.cell == 0.05)
      let expected = rows.joined().map {
        $0 == "#" ? RobotMapGrid.wall : ($0 == "." ? RobotMapGrid.free : RobotMapGrid.unknown)
      }
      precondition(scan.cells == expected, "Unexpected scan cells \(scan.cells)")
    }

    // The same mesh and expected order are checked by the portable C client.
    let fixture = URL(fileURLWithPath: "crates/engine/tests/view-slice.mesh")
    let reference = try ReferenceScan.reference(
      mesh: fixture, width: 4, height: 2, cell: 0.05, grid: "........", scannerHeight: 0.097)
    precondition(reference.cells == [2, 1, 2, 1, 2, 1, 2, 0])
    if let runtime {
      let result = try ReferenceScan.read(
        mesh: fixture, width: 4, height: 2, cell: 0.05, grid: "........", scannerHeight: 0.097, library: runtime)
      precondition(result.cells == reference.cells)
      let invalid = try? ReferenceScan.read(
        mesh: fixture, width: 4, height: 2, cell: 0.05, grid: "........", scannerHeight: .nan, library: runtime)
      precondition(invalid == nil)
    }

    // The old grid is empty and coarser. Only the wall and the four legs
    // intercept the S50 beam. Column 9 has no floor, even beside the wall.
    let slab = box(0...0.45, 0...0.30, 0...0)
    var objects = box(0.01...0.04, 0.001...0.299, 0...0.35)
    objects += box(0.11...0.29, 0.06...0.24, 0.20...0.22)
    for x in [0.11...0.14, 0.26...0.29] {
      for y in [0.06...0.09, 0.21...0.24] { objects += box(x, y, 0...0.20) }
    }
    objects += box(0.31...0.39, 0.11...0.19, 0...0.05)
    let scan1 = try scan(5, 3, cell: 0.10, floor: slab, objects: objects)
    precondition(scan1.scannerHeight == 0.088)
    check(scan1, ["#........?", "#.#..#...?", "#........?", "#........?", "#.#..#...?", "#........?"])
    let partial = try scan(5, 3, cell: 0.075, floor: slab, objects: objects)
    precondition(partial.width == 8 && partial.height == 5)
    let high = try scan(5, 3, cell: 0.10, scanner: 0.21, floor: slab, objects: objects)
    check(high, ["#........?", "#.####...?", "#.####...?", "#.####...?", "#.####...?", "#........?"])
    let low = try scan(5, 3, cell: 0.10, scanner: 0.04, floor: slab, objects: objects)
    check(low, ["#........?", "#.#..#...?", "#.....##.?", "#.....##.?", "#.#..#...?", "#........?"])

    // A riser in the floor layer, a three-cell void, then two overlapping
    // floors with trim on the upper one. In the void the middle cell is tied
    // and must use the upper floor. Nearest height alone never implies free.
    var floor = box(0...0.15, 0...0.10, 0...0) + box(0.30...0.40, 0...0.10, 0...0)
    floor += box(0.30...0.40, 0...0.10, 0.20...0.20)
    floor += [[0.075, 0.01, 0, 0.075, 0.04, 0, 0.075, 0.01, 0.20]]
    let steps = try scan(
      8, 2, floor: floor,
      objects: box(0.16...0.19, 0.01...0.04, 0.08...0.09)
        + box(0.21...0.24, 0.01...0.04, 0.28...0.29)
        + box(0.26...0.34, 0.01...0.04, 0.08...0.09),
      trim: box(0.36...0.39, 0.06...0.09, 0.28...0.29))
    check(steps, [".#.##?..", "...???.#"])

    // A face spanning four columns meets the scanner band only in the first two.
    let slope = try scan(4, 1, floor: slab, objects: [[0, 0.01, 0, 0.199, 0.01, 0.4, 0.199, 0.04, 0.4]])
    check(slope, ["##.."])
    let mismatch = try? ReferenceScan.reference(
      mesh: url, width: 4, height: 1, cell: 0.05, grid: ".#..", scannerHeight: 0.088)
    precondition(mismatch == nil)
    if let runtime {
      let bad = try? ReferenceScan.read(mesh: url, width: 4, height: 1, cell: 0.05, grid: ".#..",
                                    scannerHeight: 0.088, library: runtime)
      precondition(bad == nil)
    }
    let noFloor = try? scan(4, 1, floor: [], objects: [])
    let malformed = try? scan(4, 1, floor: slab, objects: [[0, 1, 2]])
    precondition(noFloor == nil && malformed == nil)
    print("IDEAL_SCAN_OK wall, legs, high and low boxes, riser, trim, nearest floors, clipping and unknown cells")
  }
}
