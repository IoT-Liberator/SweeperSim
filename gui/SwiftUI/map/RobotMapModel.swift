// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The robot's occupancy grid, cropped to the box of its known cells.
struct RobotMapGrid: Equatable, Sendable {
  /// The application's grid is `size` × `size` cells of `cellMM` millimetres.
  static let size = 1024
  static let cellMM = 50.0
  static let unknown: UInt8 = 0, wall: UInt8 = 1, free: UInt8 = 2, other: UInt8 = 3

  /// Virtual seconds.
  var t: Double
  /// The box: columns `x ..< x + width`, rows `y ..< y + height` of the grid.
  var x, y, width, height: Int
  /// One class per cell, row by row from row `y` up, each row from column `x`.
  var cells: [UInt8]
  var walls, free: Int

  /// Map-frame millimetres of the box's corner nearest the frame's origin.
  var cornerMM: SIMD2<Double> {
    SIMD2(Double(x - Self.size / 2) * Self.cellMM, Double(y - Self.size / 2) * Self.cellMM)
  }
  /// Map-frame millimetres of the centre of cell `(column, row)` of the box.
  func centreMM(_ column: Int, _ row: Int) -> SIMD2<Double> {
    cornerMM + SIMD2(Double(column) + 0.5, Double(row) + 0.5) * Self.cellMM
  }
  /// The cells of the box (`u` across, `v` up) in map-frame millimetres.
  var cellTransform: CGAffineTransform {
    CGAffineTransform(
      a: Self.cellMM, b: 0, c: 0, d: Self.cellMM, tx: cornerMM.x, ty: cornerMM.y)
  }
}

/// The robot's division of its map into rooms, the numbers its application
/// gave them.
struct RobotMapRooms: Equatable, Sendable {
  struct Label: Equatable, Sendable {
    var id: Int
    /// A cell of the room near its middle, in the box.
    var column, row, cells: Int
  }
  /// The box in the grid: columns `x ..< x + width`, rows `y ..< y + height`.
  var x, y, width, height: Int
  /// The room number per cell (0: none), laid out like the grid's.
  var cells: [UInt8]
  var labels: [Label]

  /// The room of the grid's cell `(column, row)`, 0 if none.
  func room(column: Int, row: Int) -> Int {
    let c = column - x, r = row - y
    guard c >= 0, r >= 0, c < width, r < height else { return 0 }
    return Int(cells[r * width + c])
  }
  /// Map-frame millimetres of a label's cell centre.
  func centreMM(_ label: Label) -> SIMD2<Double> {
    SIMD2(
      Double(x + label.column - RobotMapGrid.size / 2) + 0.5,
      Double(y + label.row - RobotMapGrid.size / 2) + 0.5) * RobotMapGrid.cellMM
  }
}

/// The pose the robot's application believes, in its own map frame.
struct RobotMapPose: Equatable, Sendable {
  var t: Double
  var valid: Bool
  /// Millimetres and radians.
  var x, y, yaw: Double
  var pathCount: Int
}

enum RobotMapStatus: Equatable, Sendable {
  /// Read, with known cells.
  case ok
  /// Read, but nothing mapped yet.
  case empty
  /// The robot's application has not made its map yet.
  case none
  /// The map could not be read; `reason` is the engine's word.
  case unreadable(reason: String)
}

/// The rigid map-to-scene transform the engine fits.
struct RobotMapFit: Equatable, Sendable {
  var rotation: Double
  var translation: SIMD2<Double>
  /// Root mean square and largest distance, metres, between a true position
  /// and its believed one carried through the fit.
  var rms, peak: Double
  var pairs: Int

  /// Scene metres of a map-frame point in millimetres.
  func scene(_ mm: SIMD2<Double>) -> SIMD2<Double> {
    let c = cos(rotation), s = sin(rotation)
    let m = mm / 1000
    return SIMD2(c * m.x - s * m.y, s * m.x + c * m.y) + translation
  }
  /// Map-frame millimetres to scene metres.
  var transform: CGAffineTransform {
    let c = cos(rotation) / 1000, s = sin(rotation) / 1000
    return CGAffineTransform(a: c, b: s, c: -s, d: c, tx: translation.x, ty: translation.y)
  }
}

/// What the robot's application believes about its map.
struct RobotMapModel: Equatable, Sendable {
  // Denominator shown while the engine is waiting for enough pose pairs.
  static let minimumPairs = 5

  var status: RobotMapStatus?
  var grid: RobotMapGrid?
  /// Increases with every new grid, for caches of its picture.
  var gridRevision = 0
  /// Only while the application has divided the map.
  var rooms: RobotMapRooms?
  var roomsRevision = 0
  var pose: RobotMapPose?
  /// The believed path, map-frame millimetres.
  var path = [SIMD2<Double>]()
  var pairCount = 0
  var fit: RobotMapFit?
  /// Virtual seconds of the newest change.
  var time: Double?

  /// Take the map as `SWEEPERSIM_READ_ROBOT_MAP` gives it: the head, the
  /// cells and the room labels.
  mutating func take(block: [UInt8]) {
    var head = sweepersim_map_v1()
    let headSize = MemoryLayout<sweepersim_map_v1>.size
    guard block.count >= headSize else { return }
    withUnsafeMutableBytes(of: &head) { $0.copyBytes(from: block[..<headSize]) }
    let t = Double(head.ns) / 1e9
    time = t
    switch head.status {
    case SWEEPERSIM_MAP_OK: status = .ok
    case SWEEPERSIM_MAP_EMPTY: status = .empty
    case SWEEPERSIM_MAP_NONE: status = RobotMapStatus.none
    default:
      let why = rowText(head.why)
      status = .unreadable(reason: why.isEmpty ? "unknown" : why)
    }
    let width = Int(head.width), height = Int(head.height), count = width * height
    let labelSize = MemoryLayout<sweepersim_room_v1>.stride
    guard block.count >= headSize + 2 * count + Int(head.rooms) * labelSize else { return }
    if count == 0 {
      grid = nil
    } else {
      let x = Int((head.left / head.cell).rounded()) + RobotMapGrid.size / 2
      let y = Int((head.bottom / head.cell).rounded()) + RobotMapGrid.size / 2
      let cells = (0..<count).map { block[headSize + 2 * $0] }
      if grid.map({ $0.cells != cells || $0.x != x || $0.y != y || $0.width != width }) ?? true {
        grid = RobotMapGrid(
          t: t, x: x, y: y, width: width, height: height, cells: cells,
          walls: cells.count { $0 == RobotMapGrid.wall }, free: cells.count { $0 == RobotMapGrid.free })
        gridRevision += 1
      }
    }
    var divided: RobotMapRooms?
    if let grid, head.rooms > 0 {
      let labels = (0..<Int(head.rooms)).map { i -> RobotMapRooms.Label in
        var label = sweepersim_room_v1()
        let start = headSize + 2 * count + i * labelSize
        withUnsafeMutableBytes(of: &label) { $0.copyBytes(from: block[start..<start + labelSize]) }
        return .init(id: Int(label.id), column: Int(label.column), row: Int(label.row), cells: Int(label.cells))
      }
      divided = RobotMapRooms(
        x: grid.x, y: grid.y, width: width, height: height,
        cells: (0..<count).map { block[headSize + 2 * $0 + 1] }, labels: labels)
    }
    if divided != rooms {
      rooms = divided
      roomsRevision += 1
    }
    pose = status == RobotMapStatus.none
      ? nil
      : RobotMapPose(
        t: t, valid: head.pose_valid != 0, x: head.x * 1000, y: head.y * 1000, yaw: head.yaw, pathCount: path.count)
    pairCount = Int(head.pairs)
    fit = head.fitted == 0
      ? nil
      : RobotMapFit(
        rotation: head.angle, translation: SIMD2(head.tx, head.ty), rms: head.rms, peak: head.peak,
        pairs: pairCount)
  }

  /// Take the believed path, in metres.
  mutating func take(path points: [sweepersim_point_v1]) {
    path = points.map { SIMD2($0.x * 1000, $0.y * 1000) }
    pose?.pathCount = path.count
  }
}
