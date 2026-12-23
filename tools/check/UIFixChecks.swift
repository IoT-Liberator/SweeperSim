// SPDX-License-Identifier: Apache-2.0
import SwiftUI
import simd

extension SessionChecks {
  private static func luminance(_ rgb: Int) -> Double {
    func linear(_ v: Int) -> Double {
      let c = Double(v) / 255
      return c <= 0.04045 ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4)
    }
    return 0.2126 * linear(rgb >> 16) + 0.7152 * linear(rgb >> 8 & 255) + 0.0722 * linear(rgb & 255)
  }
  /// WCAG contrast ratio of two sRGB colours.
  private static func contrast(_ a: Int, _ b: Int) -> Double {
    let x = luminance(a), y = luminance(b)
    return (max(x, y) + 0.05) / (min(x, y) + 0.05)
  }
  private static func lowest(_ colour: Int, over backgrounds: [Int]) -> Double {
    backgrounds.map { contrast(colour, $0) }.min()!
  }

  /// No image: the robot map's colour, and the true trail's, against every
  /// background they are drawn on, at 3:1 or more. The scene's backdrop is
  /// what `HouseScene` uses (`SceneBackdrop`), the inset and the comparison's
  /// are what `RobotMapPicture` and `RobotMapComparisonPanes` paint.
  @MainActor static func checkMapContrast() {
    var worst = Double.infinity
    var report = [String]()
    func require(_ name: String, _ colour: Int, _ backgrounds: [Int]) {
      let ratio = lowest(colour, over: backgrounds)
      worst = min(worst, ratio)
      report.append(String(format: "%@ %.2f", name, ratio))
      precondition(ratio >= 3, "\(name): contrast \(ratio) < 3 for \(String(colour, radix: 16))")
    }
    // The scene. A mesh house is light in both appearances; the grid house
    // follows the theme (dark window: night). Walls of a grid house are not
    // listed: the map's walls lie on them and no one colour is 3:1 to caps
    // and floors alike.
    for (name, theme) in [("night", SceneTheme.night), ("day", SceneTheme.day)] {
      for mesh in [false, true] {
        let backdrop = SceneBackdrop(theme: theme, mesh: mesh)
        let kind = mesh ? "mesh" : name
        require("scene \(kind) map", backdrop.map, backdrop.surfaces)
        // The night theme's blue is the scene's old look on its dark floors:
        // 2:1 to 3:1 there, reported, not required.
        if mesh || theme.background == SceneTheme.day.background {
          require("scene \(kind) trail", backdrop.trail, backdrop.surfaces)
        } else {
          report.append(String(format: "scene night trail (as it was) %.2f", lowest(backdrop.trail, over: backdrop.surfaces)))
        }
      }
    }
    // The window in dark appearance over the mesh house: the map's colour
    // before this change was the palette's, light amber.
    let before = lowest(RobotMapPalette(.dark).believed, over: SceneBackdrop.meshSurfaces)
    report.append(String(format: "(before: dark window over the mesh %.2f)", before))
    // The brushes' paint over the same surfaces: the look the scene picks for
    // the backdrop (light paint over night's floors only), first pass and full.
    for (name, theme) in [("night", SceneTheme.night), ("day", SceneTheme.day)] {
      for mesh in [false, true] {
        let backdrop = SceneBackdrop(theme: theme, mesh: mesh)
        let look = BrushFloor.Look(dark: backdrop.isDark, overhead: false)
        var lowestBrush = Double.infinity
        for side in [true, false] {
          let pixel = look.colours(side: side)[side ? 255 : 1]
          let alpha = Double(pixel >> 24) / 255
          let paint = SIMD3(Double(pixel & 255), Double(pixel >> 8 & 255), Double(pixel >> 16 & 255)) / 255
          for floor in backdrop.surfaces {
            let bg = SIMD3(Double(floor >> 16), Double(floor >> 8 & 255), Double(floor & 255)) / 255
            func lum(_ c: SIMD3<Double>) -> Double {
              func f(_ v: Double) -> Double { v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4) }
              return 0.2126 * f(c.x) + 0.7152 * f(c.y) + 0.0722 * f(c.z)
            }
            let base = lum(bg)
            let result = lum(bg * (1 - alpha) + paint)
            lowestBrush = min(lowestBrush, (max(base, result) + 0.05) / (min(base, result) + 0.05))
          }
        }
        let kind = mesh ? "mesh" : name
        worst = min(worst, lowestBrush)
        report.append(String(format: "brush %@ %.2f", kind, lowestBrush))
        precondition(lowestBrush >= 3, "brush over \(kind): \(lowestBrush)")
      }
    }
    // The inset and the comparison's panes, in both appearances: the map's
    // colour over its panel (void), the house's floors, the wash of free cells.
    for scheme in [ColorScheme.light, .dark] {
      let palette = RobotMapPalette(scheme)
      let t = palette.theme
      let panes = [t.void, t.background, palette.free, t.defaultRoom] + t.rooms
      let kind = scheme == .dark ? "dark" : "light"
      require("panes \(kind) map", palette.believed, panes)
      if scheme == .light { require("panes light trail", t.trail, panes) }
      else { report.append(String(format: "panes dark trail (as it was) %.2f", lowest(t.trail, over: panes))) }
    }
    // The robot's rooms: the walls, the path and the trail on every tint, the
    // numbers on their plates, and the tints over a house and in the scene.
    for scheme in [ColorScheme.light, .dark] {
      let palette = RobotMapPalette(scheme)
      let kind = scheme == .dark ? "dark" : "light"
      let tints = scheme == .dark ? RobotRoomTint.dark : RobotRoomTint.light
      require("rooms \(kind) map", palette.believed, tints)
      if scheme == .light { require("rooms light trail", palette.theme.trail, tints) }
      require("rooms \(kind) number", palette.plateText, [palette.plate])
      precondition(contrast(palette.plateText, palette.plate) >= 4.5)
    }
    func mixed(_ tint: Int, _ alpha: Double, _ base: Int) -> Int {
      [16, 8, 0].reduce(0) { sum, shift in
        let c = Double(tint >> shift & 255) * alpha + Double(base >> shift & 255) * (1 - alpha)
        return sum | Int(c.rounded()) << shift
      }
    }
    for scheme in [ColorScheme.light, .dark] {
      let palette = RobotMapPalette(scheme)
      let floors = palette.theme.rooms + [palette.theme.defaultRoom, palette.free]
      let over = (scheme == .dark ? RobotRoomTint.dark : RobotRoomTint.light).flatMap { tint in
        floors.map { mixed(tint, RobotRoomTint.overHouse, $0) }
      }
      require("rooms over the house \(scheme == .dark ? "dark" : "light") map", palette.believed, over)
    }
    for (name, theme) in [("night", SceneTheme.night), ("day", SceneTheme.day)] {
      for mesh in [false, true] {
        let backdrop = SceneBackdrop(theme: theme, mesh: mesh)
        let under = (backdrop.isDark ? RobotRoomTint.dark : RobotRoomTint.light).flatMap { tint in
          backdrop.surfaces.map { mixed(tint, RobotRoomTint.inScene, $0) }
        }
        require("scene \(mesh ? "mesh" : name) map on rooms", backdrop.map, under)
      }
    }
    print(String(format: "MAP_CONTRAST_OK %.2f minimum required; ", worst) + report.joined(separator: "; "))
  }

  /// The true path through the thinning, as the run keeps it: a synthetic
  /// three-hour boustrophedon (lanes 20 cm apart, semicircular turns, 5 Hz,
  /// 0.3 m/s, millimetre jitter), repeated over the same floor. Every
  /// original point within 5 cm of the kept polyline, the count bounded, and
  /// the scene draws the kept points as they are.
  @MainActor static func checkTrailShape(api: TraceLibrary) {
    typealias P = SIMD2<Double>
    var path = [P]()
    var sweep = 0, along = 0.0
    let step = 0.06, lane = 0.2, width = 6.0, lanes = 15
    // One sweep: lanes along x, joined by half circles of radius 0.1 m.
    func sweepPoints(_ offset: P) -> [P] {
      var result = [P]()
      for k in 0..<lanes {
        let y = Double(k) * lane
        let direction: Double = k % 2 == 0 ? 1 : -1
        var s = 0.0
        while s < width {
          result.append(P(direction > 0 ? s : width - s, y) + offset)
          s += step
        }
        if k < lanes - 1 {
          let cx = direction > 0 ? width : 0, count = max(1, Int((Double.pi * 0.1 / step).rounded()))
          for i in 1...count {
            let a = Double.pi * Double(i) / Double(count)
            result.append(P(cx + direction * 0.1 * sin(a), y + 0.1 - 0.1 * cos(a)) + offset)
          }
        }
      }
      return result
    }
    while path.count < 54_000 {
      let offset = P(0.1 * Double(sweep % 5), 0.05 * Double(sweep % 3))
      let sweepRun = sweepPoints(offset)
      path += sweep % 2 == 0 ? sweepRun : sweepRun.reversed()
      sweep += 1
      along += 1
    }
    path = Array(path.prefix(54_000)).enumerated().map { i, p in
      p + P(0.003 * sin(Double(i) * 1.7), 0.003 * cos(Double(i) * 2.3))
    }
    // Replay both historical paths against the shared, single-pass trail.
    // The old application drained a few dozen points into batch trails, each
    // point then into the run's trail; and one trail fed directly.
    var run = LegacyTrail(), direct = LegacyTrail()
    var index = 0, size = 1
    while index < path.count {
      var batch = LegacyTrail()
      for p in path[index..<min(path.count, index + size)] { batch.append(CGPoint(x: p.x, y: p.y)) }
      for p in batch.points { run.append(p) }
      index += size
      size = size % 40 + 7
    }
    for p in path { direct.append(CGPoint(x: p.x, y: p.y)) }

    let stream = LinuxOutput(trace: api)
    for p in path { stream.consume("POSE x=\(p.x) y=\(p.y) yaw=0 rays=0") }
    let kept = stream.take().trail
    precondition(kept == direct.points && LinuxTrail.limit == LegacyTrail.limit)
    print("SHARED_TRAIL_OK \(path.count) poses, \(kept.count) kept, exact oracle match")

    // What the trail takes as new positions: those 5 mm from the last one.
    var distinct = [CGPoint]()
    for p in path {
      let point = CGPoint(x: p.x, y: p.y)
      if let last = distinct.last, hypot(last.x - point.x, last.y - point.y) < LegacyTrail.merge { continue }
      distinct.append(point)
    }
    // Distance from every original point to the kept polyline, through a
    // grid of its segments.
    func worstError(_ kept: [CGPoint]) -> Double {
      let k = kept.map { P(Double($0.x), Double($0.y)) }
      let cell = 0.25
      var grid = [SIMD2<Int>: [Int]]()
      for i in 1..<k.count {
        let lo = SIMD2(min(k[i - 1].x, k[i].x), min(k[i - 1].y, k[i].y)) - 0.1
        let hi = SIMD2(max(k[i - 1].x, k[i].x), max(k[i - 1].y, k[i].y)) + 0.1
        for gx in Int((lo.x / cell).rounded(.down))...Int((hi.x / cell).rounded(.down)) {
          for gy in Int((lo.y / cell).rounded(.down))...Int((hi.y / cell).rounded(.down)) {
            grid[SIMD2(gx, gy), default: []].append(i)
          }
        }
      }
      var worst = 0.0
      for p in path {
        var best = Double.infinity
        for i in grid[SIMD2(Int((p.x / cell).rounded(.down)), Int((p.y / cell).rounded(.down)))] ?? [] {
          let a = k[i - 1], c = k[i] - a, l2 = (c * c).sum()
          let t = l2 > 0 ? min(1, max(0, ((p - a) * c).sum() / l2)) : 0
          let d = p - (a + c * t)
          best = min(best, (d * d).sum().squareRoot())
        }
        worst = max(worst, best)
      }
      return worst
    }
    var summary = [String]()
    for (name, trail) in [("run", run), ("direct", direct)] {
      let error = worstError(trail.points)
      var gap = 0.0
      for (a, b) in zip(trail.points, trail.points.dropFirst()).dropLast(LegacyTrail.recent) {
        gap = max(gap, hypot(a.x - b.x, a.y - b.y))
      }
      precondition(error <= 0.05, "\(name): a point is \(error) m from the kept path")
      precondition(trail.points.count <= LegacyTrail.limit, "\(name): \(trail.points.count) points")
      precondition(gap <= LegacyTrail.span + 1e-9, "\(name): kept points \(gap) m apart")
      precondition(trail.points.first == CGPoint(x: path[0].x, y: path[0].y))
      precondition(trail.points.last == CGPoint(x: path.last!.x, y: path.last!.y))
      precondition(trail.points.suffix(LegacyTrail.recent).elementsEqual(distinct.suffix(LegacyTrail.recent)))
      // The scene draws what the run keeps, every point, in whole chunks.
      precondition(TrailPresentation.points(trail.points) == trail.points)
      let chunks = (trail.points.count + TrailPresentation.chunkSize - 2) / TrailPresentation.chunkSize
      summary.append(String(format: "%@ %d of %d points, %.1f mm worst, %.2f m longest gap, %d chunks",
        name, trail.points.count, path.count, error * 1000, gap, chunks))
    }
    // The bench's own history is not thinned by the run; its presentation
    // keeps the bound and its recent part.
    let long = (0..<60_000).map { CGPoint(x: Double($0) * 0.01, y: 0) }
    let shown = TrailPresentation.points(long)
    precondition(shown.count <= TrailPresentation.segmentLimit + 1 && shown.last == long.last && shown.first == long.first)
    print("TRAIL_SHAPE_OK \(summary.joined(separator: "; ")); limit \(LegacyTrail.limit) points")
  }
}

// Test-only, independent reference retained from the original viewer.
/// The robot's true path, positions in scene metres. The most recent
/// `recent` positions stay as they came (the live end of the trail); older ones
/// are thinned by shape, not by index: a position is dropped only when the
/// straight chord between the kept positions around it passes within
/// `tolerance` of it, and two kept positions are never further apart along
/// the path than `span`. Thinning is a single online pass (an opening window
/// from the last kept position), so a position's error is fixed when it is
/// dropped and does not grow with later compaction. Kept positions are
/// always original ones. The first point and the most recent point survive.
///
/// Memory is bounded by `limit` points (256 KiB). A three-hour run at 5 Hz is
/// 54,000 raw positions; by shape they leave a few thousand. Only a path that
/// still needs more than `limit` (not seen: a zigzag of 5 cm amplitude for
/// hours) halves the older kept points, the one case with a larger error.
/// Chained twice (a batch, then the run) the error is at most twice
/// `tolerance + merge`, which is 5 cm.
struct LegacyTrail {
  static let limit = 16_384
  static let recent = 1024
  /// Largest distance, metres, from a dropped position to the chord that
  /// replaces it.
  static let tolerance = 0.02
  /// Largest path length, metres, between two kept positions.
  static let span = 1.0
  /// A position this close to the last one is not a new one.
  static let merge = 0.005
  private(set) var points = [CGPoint]()
  /// `points[..<decided]` are final; the last of them anchors the open window.
  private var decided = 0
  /// `points[decided..<decided + window]` are admitted: each is within
  /// `tolerance` of the chord from the anchor to the last of them.
  private var window = 0

  mutating func append(_ point: CGPoint) {
    if let last = points.last, hypot(last.x - point.x, last.y - point.y) < Self.merge { return }
    points.append(point)
    settle()
    if points.count > Self.limit { halve() }
  }

  private func admits(_ candidate: CGPoint) -> Bool {
    let anchor = points[decided - 1]
    let a = SIMD2(Double(anchor.x), Double(anchor.y)), c = SIMD2(Double(candidate.x), Double(candidate.y))
    let chord = c - a, length2 = chord.x * chord.x + chord.y * chord.y
    var along = 0.0, previous = a
    for q in points[decided..<decided + window] {
      let p = SIMD2(Double(q.x), Double(q.y))
      along += hypot(p.x - previous.x, p.y - previous.y)
      previous = p
      let t = length2 > 0 ? min(1, max(0, ((p - a) * chord).sum() / length2)) : 0
      let d = p - (a + chord * t)
      if (d * d).sum() > Self.tolerance * Self.tolerance { return false }
    }
    return along + hypot(c.x - previous.x, c.y - previous.y) <= Self.span
  }

  /// Move positions that left the recent segment into the window or fix them.
  private mutating func settle() {
    while points.count - decided - window > Self.recent {
      if decided == 0 {
        decided = 1
      } else if window == 0 || admits(points[decided + window]) {
        window += 1
      } else {
        // The last admitted position ends the chord; those between it and the
        // anchor are dropped.
        let end = decided + window - 1
        points.removeSubrange(decided..<end)
        decided += 1
        window = 0
      }
    }
  }

  private mutating func halve() {
    guard decided > 2 else { return }
    var thin = [CGPoint]()
    thin.reserveCapacity(decided / 2 + 1)
    for i in 0..<decided where i % 2 == 0 || i == decided - 1 { thin.append(points[i]) }
    points.replaceSubrange(0..<decided, with: thin)
    decided = thin.count
  }
}
