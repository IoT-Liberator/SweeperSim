// SPDX-License-Identifier: Apache-2.0
// Reference decoder, clock reconstruction and fit for synthetic parity checks.
// This source is excluded from all app targets.
import Foundation
import simd

extension RobotMapGrid {
  /// Runs coded as `ROBOT_MAP_GRID … rle=` codes them; nil unless they fill
  /// the box exactly and agree with the counts.
  static func decode(runs base64: Substring, count: Int, walls: Int, free: Int) -> [UInt8]? {
    guard let runs = Data(base64Encoded: String(base64)) else { return nil }
    var cells = [UInt8]()
    cells.reserveCapacity(count)
    var seen = (walls: 0, free: 0)
    for run in runs {
      let kind = run >> 6
      let length = Int(run & 63) + 1
      guard cells.count + length <= count else { return nil }
      cells.append(contentsOf: repeatElement(kind, count: length))
      if kind == Self.wall { seen.walls += length } else if kind == Self.free { seen.free += length }
    }
    return cells.count == count && seen == (walls, free) ? cells : nil
  }
}

struct ReferenceMapPose: Equatable, Sendable {
  var t: Double
  var valid: Bool
  /// Millimetres and radians.
  var x, y, yaw: Double
  var pathCount: Int
  /// The simulator's true pose (metres, radians) `ReferenceMap.lag` seconds
  /// before `t`, filled in by `LinuxOutput` from the POSE lines; nil until
  /// their timing is known.
  var truth: SIMD3<Double>?
}

enum RobotMapLine: Equatable, Sendable {
  case status(t: Double, RobotMapStatus)
  case grid(RobotMapGrid)
  case pose(ReferenceMapPose)
  /// Points `from ..< to` of the believed path, map-frame millimetres.
  case path(t: Double, from: Int, to: Int, points: [SIMD2<Double>])

  /// Virtual seconds of the line.
  var time: Double {
    switch self {
    case .status(let t, _), .path(let t, _, _, _): t
    case .grid(let grid): grid.t
    case .pose(let pose): pose.t
    }
  }
}

/// A `ROBOT_MAP_*` line; nil for anything else or a line that does not
/// hold together.
func parseRobotMap(_ line: String) -> RobotMapLine? {
  guard line.hasPrefix("ROBOT_MAP_") else { return nil }
  let words = line.split(separator: " ")
  guard words.count >= 2 else { return nil }
  var d = [Substring: Substring]()
  for word in words.dropFirst() {
    guard let equals = word.firstIndex(of: "=") else { continue }
    d[word[..<equals]] = word[word.index(after: equals)...]
  }
  func number(_ key: Substring) -> Double? { d[key].flatMap { Double($0) }.flatMap { $0.isFinite ? $0 : nil } }
  func integer(_ key: Substring) -> Int? { d[key].flatMap { Int($0) } }
  guard let t = number("t") else { return nil }
  switch words[0] {
  case "ROBOT_MAP_STATUS":
    switch d["state"] {
    case "ok": return .status(t: t, .ok)
    case "empty": return .status(t: t, .empty)
    case "none": return .status(t: t, .none)
    case "unreadable": return .status(t: t, .unreadable(reason: String(d["reason"] ?? "unknown")))
    default: return nil
    }
  case "ROBOT_MAP_GRID":
    let size = RobotMapGrid.size
    guard let x = integer("x"), let y = integer("y"), let w = integer("w"), let h = integer("h"),
      let walls = integer("walls"), let free = integer("free"), let runs = d["rle"],
      integer("size") == size, number("cell_mm") == RobotMapGrid.cellMM,
      x >= 0, y >= 0, w > 0, h > 0, x + w <= size, y + h <= size,
      let cells = RobotMapGrid.decode(runs: runs, count: w * h, walls: walls, free: free)
    else { return nil }
    return .grid(RobotMapGrid(t: t, x: x, y: y, width: w, height: h, cells: cells, walls: walls, free: free))
  case "ROBOT_MAP_POSE":
    guard let valid = integer("valid"), let x = number("x_mm"), let y = number("y_mm"),
      let count = integer("path"), count >= 0
    else { return nil }
    // A pose whose heading is not a number is no pose.
    let yaw = number("yaw")
    return .pose(
      ReferenceMapPose(t: t, valid: valid != 0 && yaw != nil, x: x, y: y, yaw: yaw ?? 0, pathCount: count))
  case "ROBOT_MAP_PATH":
    guard let from = integer("from"), let to = integer("to"), from >= 0, to >= from,
      let text = d["pts"]
    else { return nil }
    var points = [SIMD2<Double>]()
    points.reserveCapacity(to - from)
    for pair in text.split(separator: ";") {
      let xy = pair.split(separator: ",")
      guard xy.count == 2, let px = Double(xy[0]), let py = Double(xy[1]) else { return nil }
      points.append(SIMD2(px, py))
    }
    return points.count == to - from ? .path(t: t, from: from, to: to, points: points) : nil
  default:
    return nil
  }
}

/// Virtual time of the POSE lines, which carry none. The engine writes one
/// at the first step at or after each multiple of 0.2 s once the MCU link is
/// open, so POSE line n belongs to the grid point g0 + 0.2 n. g0 follows from
/// the lines that do carry the time: a POSE line written for grid point g at
/// a time `now` with g <= now < g + 0.2 says, about every timed line before
/// it, g > t - 0.2, and about every timed line after it, g <= t. The bounds
/// narrow as lines arrive until one grid point is left; tools/allwinner-r16/map/
/// map_log.py `poses` does the same over a whole log.
struct PoseClock {
  static let period = 0.2
  /// Times in the log have three decimals.
  private static let slack = 0.0015
  private static let kept = 256
  /// POSE lines so far.
  private(set) var count = 0
  private var low = -Double.infinity, high = Double.infinity
  private var lastTimed: Double?
  /// The first and last POSE line since the last timed line.
  private var firstSince: Int?, lastSince: Int?
  /// The newest poses: line number and pose.
  private var recent = [(n: Int, pose: SIMD3<Double>)]()

  mutating func pose(x: Double, y: Double, yaw: Double) {
    let n = count
    count += 1
    if firstSince == nil {
      firstSince = n
      if let lastTimed { low = max(low, lastTimed - Self.period - Self.period * Double(n)) }
    }
    lastSince = n
    if recent.count == Self.kept { recent.removeFirst(Self.kept / 2) }
    recent.append((n, SIMD3(x, y, yaw)))
  }

  mutating func timed(_ t: Double) {
    if let n = lastSince { high = min(high, t - Self.period * Double(n)) }
    firstSince = nil
    lastSince = nil
    lastTimed = t
  }

  /// The time of POSE line 0, once the lines allow only one.
  var origin: Double? {
    guard low.isFinite, high.isFinite else { return nil }
    let first = (low + Self.slack) / Self.period
    let last = (high + Self.slack) / Self.period
    guard floor(first) + 1 == floor(last) else { return nil }
    return floor(last) * Self.period
  }

  /// The true pose at virtual time `t`, between the two POSE lines around it.
  func truth(at t: Double) -> SIMD3<Double>? {
    guard let origin, let newest = recent.last else { return nil }
    let index = (t - origin) / Self.period
    let n = Int(floor(index))
    guard n >= recent[0].n, n <= newest.n else { return nil }
    let a = recent[n - recent[0].n].pose
    guard n < newest.n else { return index == Double(n) ? a : nil }
    let b = recent[n + 1 - recent[0].n].pose
    let w = index - Double(n)
    let turn = atan2(sin(b.z - a.z), cos(b.z - a.z))
    return SIMD3(a.x + w * (b.x - a.x), a.y + w * (b.y - a.y), a.z + w * turn)
  }
}

extension RobotMapFit {
  /// nil when the pairs are too few or too close together to fix a rotation.
  static func fitting(
    _ pairs: [(believed: SIMD2<Double>, truth: SIMD2<Double>)], minimum: Int, spread: Double
  ) -> RobotMapFit? {
    guard pairs.count >= minimum else { return nil }
    let count = Double(pairs.count)
    let mb = pairs.reduce(SIMD2<Double>.zero) { $0 + $1.believed } / count
    let mt = pairs.reduce(SIMD2<Double>.zero) { $0 + $1.truth } / count
    var cross = 0.0, dot = 0.0, a = 0.0, b = 0.0, d = 0.0
    for (p, q) in pairs {
      let u = p - mb, v = q - mt
      cross += u.x * v.y - u.y * v.x
      dot += u.x * v.x + u.y * v.y
      a += v.x * v.x
      b += v.x * v.y
      d += v.y * v.y
    }
    // The larger principal spread of the true positions, metres.
    let widest = sqrt(max(0, (a + d + hypot(a - d, 2 * b)) / 2 / count))
    guard widest >= spread, hypot(cross, dot) > 1e-12 else { return nil }
    let rotation = atan2(cross, dot)
    let c = cos(rotation), s = sin(rotation)
    let translation = mt - SIMD2(c * mb.x - s * mb.y, s * mb.x + c * mb.y)
    var squares = 0.0, peak = 0.0
    for (p, q) in pairs {
      let carried = SIMD2(c * p.x - s * p.y, s * p.x + c * p.y) + translation
      let miss = hypot(carried.x - q.x, carried.y - q.y)
      squares += miss * miss
      peak = max(peak, miss)
    }
    return RobotMapFit(
      rotation: rotation, translation: translation, rms: sqrt(squares / count), peak: peak,
      pairs: pairs.count)
  }
}

/// What the robot's application believes about its map, as the run's
/// `ROBOT_MAP_*` lines tell it.
struct ReferenceMap: Equatable, Sendable {
  /// The believed pose in a map line is older than the line by 0.4 to 0.9 s
  /// (tools/diag/validate/slam_series.py): it is paired with the true pose this
  /// much earlier.
  static let lag = 0.7
  /// Poses needed before the map is laid over the house, and how far apart
  /// (metres, principal spread) the true positions must be.
  static let minimumPairs = 5
  static let minimumSpread = 0.25
  /// A believed pose counts once its path has this many points, as in
  /// slam_series.py: before that the robot has not started out.
  static let minimumPath = 5

  var status: RobotMapStatus?
  var grid: RobotMapGrid?
  /// Increases with every new grid, for caches of its picture.
  var gridRevision = 0
  var pose: ReferenceMapPose?
  /// The believed path, map-frame millimetres.
  var path = [SIMD2<Double>]()
  /// A path line was missed: the path shown is incomplete until it is sent whole.
  var pathGap = false
  /// Believed and true positions in metres, one per map line that has both.
  var pairs = [ReferenceMapPose]()
  var fit: RobotMapFit?
  /// Virtual seconds of the newest line.
  var time: Double?

  mutating func apply(_ lines: [RobotMapLine]) {
    var paired = false
    for line in lines {
      switch line {
      case .status(let t, let status):
        time = t
        self.status = status
        switch status {
        case .none:
          grid = nil
          pose = nil
          path = []
          pathGap = false
          paired = forget() || paired
        case .empty:
          grid = nil
          paired = forget() || paired
        case .ok, .unreadable:
          break
        }
      case .grid(let grid):
        time = grid.t
        self.grid = grid
        gridRevision += 1
      case .pose(let pose):
        time = pose.t
        self.pose = pose
        if pose.valid && pose.pathCount >= Self.minimumPath && pose.truth != nil {
          pairs.append(pose)
          paired = true
        }
      case .path(let t, let from, let to, let points):
        time = t
        if from == 0 {
          // A path that got shorter belongs to a new map, in a new frame.
          if to < path.count { paired = forget() || paired }
          path = points
          pathGap = false
        } else if from == path.count {
          path += points
        } else {
          pathGap = true
          path = Array(path.prefix(from)) + points
        }
      }
    }
    if paired { refit() }
  }

  /// Drop the pairs of an earlier map; true if there were any.
  private mutating func forget() -> Bool {
    let had = !pairs.isEmpty
    pairs = []
    fit = nil
    return had
  }

  private mutating func refit() {
    let points = pairs.compactMap { pose -> (believed: SIMD2<Double>, truth: SIMD2<Double>)? in
      guard let truth = pose.truth else { return nil }
      return (SIMD2(pose.x, pose.y) / 1000, SIMD2(truth.x, truth.y))
    }
    fit = RobotMapFit.fitting(points, minimum: Self.minimumPairs, spread: Self.minimumSpread)
  }
}


final class MapOracle {
  var map = ReferenceMap()
  private var clock = PoseClock()

  func consume(_ line: String) {
    if var item = parseRobotMap(line) {
      clock.timed(item.time)
      if case .pose(var pose) = item {
        pose.truth = clock.truth(at: pose.t - ReferenceMap.lag)
        item = .pose(pose)
      }
      map.apply([item])
    } else if let pose = parsePose(line) {
      clock.pose(x: pose.x, y: pose.y, yaw: pose.yaw)
    } else if line.hasPrefix("CORE virtual="),
              let t = Double(line.dropFirst(13).prefix { $0 != " " }) {
      clock.timed(t)
    }
  }
}

// Independent test reference from the original viewer.
private func parsePose(_ line: String) -> (x: Double, y: Double, yaw: Double, rays: Int)? {
  guard line.hasPrefix("POSE ") else { return nil }
  var d = [String: String]()
  for token in line.dropFirst(5).split(separator: " ") {
    let pair = token.split(separator: "=", maxSplits: 1)
    if pair.count == 2 { d[String(pair[0])] = String(pair[1]) }
  }
  guard let x = d["x"].flatMap(Double.init),
    let y = d["y"].flatMap(Double.init),
    let yaw = d["yaw"].flatMap(Double.init),
    let rays = d["rays"].flatMap(Int.init)
  else { return nil }
  return (x, y, yaw, rays)
}
