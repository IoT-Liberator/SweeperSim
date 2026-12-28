// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import SwiftUI
import simd

/// The floor under the brushes is cut in squares of `cells` × `cells` nodes
/// spaced `spacing` metres apart; only what a brush has reached is held.
enum FloorTiles {
  static let cells = 48
  static let spacing = 0.01
  static let span = Double(cells) * spacing
  typealias Key = SIMD2<Int>
}

/// What the main brush has covered of one square. The shape is the union of
/// the swept sections, so no number of passes makes it darker, and it is drawn
/// as triangles with a sharp edge at any zoom: a node is covered or not, and an
/// uncovered one knows the way to the nearest covered point, which places the
/// edge between the nodes.
final class BrushTile {
  static let bias: Float = 0.005  // metres, above the grid and its wall shading
  static let nodes = FloorTiles.cells + 1
  let key: FloorTiles.Key
  let node = SCNNode()
  private(set) var inside = [Bool](repeating: false, count: nodes * nodes)
  private var toward = [SIMD2<Float>](repeating: SIMD2(.infinity, .infinity), count: nodes * nodes)
  private var heights = [Float](repeating: 0, count: nodes * nodes)

  init(_ key: FloorTiles.Key) {
    self.key = key
    node.simdPosition = Vec(Float(Double(key.x) * FloorTiles.span), Float(Double(key.y) * FloorTiles.span), 0)
  }

  /// Returns whether the shape changed.
  func cover(_ k: Int, height: Float) -> Bool {
    guard !inside[k] else { return false }
    inside[k] = true
    heights[k] = height + Self.bias
    return true
  }

  func near(_ k: Int, _ offset: SIMD2<Float>) -> Bool {
    guard !inside[k], simd_length_squared(offset) < simd_length_squared(toward[k]) else { return false }
    toward[k] = offset
    return true
  }

  /// Where the edge of the shape crosses from the uncovered node `out` to the
  /// covered one `in`, a spacing away in the direction `e`.
  private func edge(_ out: Int, _ e: SIMD2<Float>) -> Float {
    let v = toward[out], h = Float(FloorTiles.spacing), along = simd_dot(v, e)
    guard v.x.isFinite, along > 1e-9 else { return h / 2 }
    return min(h, max(0, simd_length_squared(v) / along))
  }

  private func vertex(_ i: Int, _ j: Int) -> SCNVector3 {
    let h = Float(FloorTiles.spacing)
    return SCNVector3(Float(i) * h, Float(j) * h, heights[j * Self.nodes + i])
  }

  /// The covered part of every cell; whole cells of one height in a row are
  /// one rectangle.
  func geometry() -> SCNGeometry? {
    var vertices = [SCNVector3](), indices = [UInt32]()
    func polygon(_ corners: [SCNVector3]) {
      let first = UInt32(vertices.count)
      vertices.append(contentsOf: corners)
      for i in 1..<corners.count - 1 {
        indices.append(contentsOf: [first, first + UInt32(i), first + UInt32(i + 1)])
      }
    }
    let n = Self.nodes, h = Float(FloorTiles.spacing)
    for j in 0..<FloorTiles.cells {
      var run: (from: Int, to: Int, z: Float)?
      func flush() {
        guard let r = run else { return }
        let x0 = Float(r.from) * h, x1 = Float(r.to) * h, y0 = Float(j) * h, y1 = Float(j + 1) * h
        polygon([SCNVector3(x0, y0, r.z), SCNVector3(x1, y0, r.z), SCNVector3(x1, y1, r.z), SCNVector3(x0, y1, r.z)])
        run = nil
      }
      for i in 0..<FloorTiles.cells {
        let k = j * n + i
        // Counterclockwise from the low corner.
        let at = [(i, j), (i + 1, j), (i + 1, j + 1), (i, j + 1)]
        let ids = [k, k + 1, k + n + 1, k + n]
        let on = ids.map { inside[$0] }
        if on.allSatisfy({ $0 }) {
          let z = heights[k]
          if ids.allSatisfy({ abs(heights[$0] - z) < 0.0005 }) {
            if let r = run, abs(r.z - z) < 0.0005 {
              run!.to = i + 1
            } else {
              flush()
              run = (i, i + 1, z)
            }
            continue
          }
        }
        flush()
        guard on.contains(true) else { continue }
        func corner(_ c: Int) -> SCNVector3 { vertex(at[c].0, at[c].1) }
        // Between corner `c` and its neighbour `d`, one covered, one not.
        func crossing(_ c: Int, _ d: Int) -> SCNVector3 {
          let (from, to) = on[c] ? (d, c) : (c, d)
          let e = SIMD2(Float(at[to].0 - at[from].0), Float(at[to].1 - at[from].1))
          let s = edge(ids[from], e)
          var p = corner(from)
          p.x += CGFloat(e.x * s)
          p.y += CGFloat(e.y * s)
          p.z = CGFloat(heights[ids[to]])
          return p
        }
        // Two opposite corners alone are two pieces, not one.
        if on[0] == on[2] && on[1] == on[3] && on[0] != on[1] {
          for c in 0..<4 where on[c] { polygon([crossing(c, (c + 3) % 4), corner(c), crossing(c, (c + 1) % 4)]) }
          continue
        }
        var shape = [SCNVector3]()
        for c in 0..<4 {
          if on[c] { shape.append(corner(c)) }
          if on[c] != on[(c + 1) % 4] { shape.append(crossing(c, (c + 1) % 4)) }
        }
        polygon(shape)
      }
      flush()
    }
    guard !indices.isEmpty else { return nil }
    return SCNGeometry(sources: [SCNGeometrySource(vertices: vertices)],
                       elements: [SCNGeometryElement(indices: indices, primitiveType: .triangles)])
  }
}

/// One brush's marks on the floor, kept for the whole run: the main brush's
/// covered area, or the side brush's fine arcs. Hidden marks are still taken in.
final class BrushFloor {
  typealias Key = FloorTiles.Key
  typealias Point = SIMD3<Double>
  /// The width of an arc on the floor, metres: an ink weight, not the model's.
  static let lineWidth = 0.003
  static let lineBias = 0.006
  /// An arc is left out where an earlier one already is, to this many metres;
  /// so what is drawn is bounded by the floor, not by the length of the run.
  static let lineSpacing = 0.005
  /// Arcs drawn from one mesh.
  static let chunk = 2048
  let root = SCNNode()
  private(set) var tiles = [Key: BrushTile]()
  private var dirty = Set<Key>()
  private struct Chunk {
    let node = SCNNode()
    var mesh = Mesh()
  }
  private var chunks = [Chunk]()
  private var stale = 0
  /// Per square, the tick at which an arc first reached each of its cells.
  private var inked = [Key: [UInt64]]()
  private var grid = [UInt8]()
  private var columns = 0
  private var cell = 1.0
  private var look: Look?
  private let material = SCNMaterial()
  private let isSide: Bool

  init(side: Bool) {
    isSide = side
    material.lightingModel = .constant
    material.isDoubleSided = true
    material.writesToDepthBuffer = false
  }

  /// A scene given as a grid has no marks on its walls or where it has no floor.
  func fit(grid: [UInt8] = [], columns: Int = 0, cell: Double = 1) {
    clear()
    self.grid = grid
    self.columns = columns
    self.cell = cell
  }

  func clear() {
    root.childNodes.forEach { $0.removeFromParentNode() }
    tiles.removeAll()
    dirty.removeAll()
    chunks.removeAll()
    inked.removeAll()
    stale = 0
  }

  private func floorless(_ x: Double, _ y: Double) -> Bool {
    guard !grid.isEmpty else { return false }
    let i = Int(floor(x / cell)), j = Int(floor(y / cell))
    let k = j * columns + i
    return i < 0 || j < 0 || i >= columns || k >= grid.count || grid[k] == 35 || grid[k] == 63
  }

  /// The section swept between two places of the roller, its ends `a`, `b`
  /// then `c`, `d`. On a pivot the two cross: inside is by the even-odd rule.
  func band(_ a: Point, _ b: Point, _ c: Point, _ d: Point) {
    let corners = [a, b, c, d].map { SIMD2($0.x, $0.y) }
    let h = FloorTiles.spacing, z = Float((a.z + b.z + c.z + d.z) / 4)
    let low = corners.reduce(corners[0], simd_min) - h, high = corners.reduce(corners[0], simd_max) + h
    let first = SIMD2(Int(ceil(low.x / h)), Int(ceil(low.y / h)))
    let last = SIMD2(Int(floor(high.x / h)), Int(floor(high.y / h)))
    guard first.x <= last.x, first.y <= last.y, last.x - first.x < 1000, last.y - first.y < 1000 else { return }
    for y in first.y...last.y {
      for x in first.x...last.x {
        let p = SIMD2(Double(x), Double(y)) * h
        var odd = false, away = SIMD2<Double>(.infinity, .infinity), least = Double.infinity
        for i in 0..<4 {
          let u = corners[i], v = corners[(i + 1) % 4]
          if (u.y > p.y) != (v.y > p.y) && u.x + (p.y - u.y) / (v.y - u.y) * (v.x - u.x) > p.x { odd.toggle() }
          let side = v - u, length = simd_length_squared(side)
          let t = length > 0 ? min(1, max(0, simd_dot(p - u, side) / length)) : 0
          let offset = u + side * t - p
          if simd_length_squared(offset) < least {
            least = simd_length_squared(offset)
            away = offset
          }
        }
        put(x, y, covered: (odd || least < 1e-12) && !floorless(p.x, p.y), away: SIMD2<Float>(away), height: z)
      }
    }
  }

  /// A node on a side of a square is a node of its neighbour too.
  private func put(_ x: Int, _ y: Int, covered: Bool, away: SIMD2<Float>, height: Float) {
    // Beyond a spacing no edge is between this node and a covered one.
    if !covered && simd_length_squared(away) > 2.25 * Float(FloorTiles.spacing * FloorTiles.spacing) { return }
    let n = FloorTiles.cells
    let kx = x >= 0 ? x / n : (x + 1) / n - 1, ky = y >= 0 ? y / n : (y + 1) / n - 1
    let lx = x - kx * n, ly = y - ky * n
    for dy in (ly == 0 ? -1 : 0)...0 {
      for dx in (lx == 0 ? -1 : 0)...0 {
        let key = Key(kx + dx, ky + dy)
        let tile = tiles[key] ?? BrushTile(key)
        tiles[key] = tile
        let k = (ly - dy * n) * BrushTile.nodes + lx - dx * n
        if covered ? tile.cover(k, height: height) : tile.near(k, away) { dirty.insert(key) }
      }
    }
  }

  /// A piece of a side brush's arc, drawn by the run at `tick`.
  func stroke(_ start: Point, _ end: Point, tick: UInt64) {
    let along = SIMD2(end.x - start.x, end.y - start.y), length = simd_length(along)
    let middle = (start + end) / 2
    guard length > 1e-6, !floorless(middle.x, middle.y), !floorless(end.x, end.y) else { return }
    // Both are asked and inked, so no short cut here.
    let old = [ink(middle, tick), ink(end, tick)]
    guard old != [true, true] else { return }
    if chunks.last.map({ $0.mesh.indices.count >= Self.chunk * 6 }) ?? true {
      let new = Chunk()
      new.node.renderingOrder = SceneOrder.sideBrush
      root.addChildNode(new.node)
      chunks.append(new)
    }
    let across = SIMD2(-along.y, along.x) / length * (Self.lineWidth / 2)
    func corner(_ p: Point, _ sign: Double) -> Vec {
      vec(p.x + sign * across.x, p.y + sign * across.y, p.z + Self.lineBias)
    }
    chunks[chunks.count - 1].mesh.quad(corner(start, 1), corner(start, -1), corner(end, -1), corner(end, 1))
    stale = min(stale, chunks.count - 1)
  }

  /// Whether an arc drawn well before `tick` is at `p`; marks `p` for this one.
  private func ink(_ p: Point, _ tick: UInt64) -> Bool {
    let n = Int((FloorTiles.span / Self.lineSpacing).rounded())
    let x = Int(floor(p.x / Self.lineSpacing)), y = Int(floor(p.y / Self.lineSpacing))
    let key = Key(x >= 0 ? x / n : (x + 1) / n - 1, y >= 0 ? y / n : (y + 1) / n - 1)
    let k = (y - key.y * n) * n + x - key.x * n
    if inked[key] == nil { inked[key] = [UInt64](repeating: .max, count: n * n) }
    let first = inked[key]![k]
    if first == .max {
      inked[key]![k] = tick
      return false
    }
    // A tenth of a second: the next pieces of the same arc meet their own ink.
    return tick > first && tick - first > 7_200_000
  }

  struct Look: Equatable {
    let dark, overhead: Bool

    /// The translucent wash of an active control is the amount of floor left
    /// visible, plus a second wash on the covered area.
    var wash: Double { dark ? 0.18 : 0.12 }
    func opacity(side: Bool) -> Double {
      let extra = dark ? 0.10 : wash  // mac.dark.btn, mac.light.btnon
      return side ? 1 - wash : 1 - wash - extra
    }

    /// Red, green and blue in sRGB.
    func colour(side: Bool) -> SIMD3<Float> {
      var environment = EnvironmentValues()
      environment.colorScheme = dark ? .dark : .light
      // Mix the green token towards label ink to retain at least 3:1
      // against the scene's room palette even through the wash.
      let label = Color.primary.resolve(in: environment)
      let ok = Theme.ok.resolve(in: environment)
      let weight: Float = side ? 1 : (dark ? 0.65 : 0.55)
      return SIMD3(ok.red, ok.green, ok.blue) * (1 - weight) + SIMD3(label.red, label.green, label.blue) * weight
    }
  }

  func display(_ new: Look, visible: Bool) {
    if root.isHidden == visible { root.isHidden = !visible }
    guard visible else { return }
    if new != look {
      let c = new.colour(side: isSide)
      material.diffuse.contents = NSColor(srgbRed: CGFloat(c.x), green: CGFloat(c.y), blue: CGFloat(c.z), alpha: 1)
      material.transparency = CGFloat(new.opacity(side: isSide))
      material.readsFromDepthBuffer = !new.overhead
      look = new
    }
    for key in dirty {
      guard let tile = tiles[key], let geometry = tile.geometry() else { continue }
      geometry.materials = [material]
      tile.node.geometry = geometry
      if tile.node.parent == nil {
        tile.node.renderingOrder = SceneOrder.mainBrush
        root.addChildNode(tile.node)
      }
    }
    dirty.removeAll(keepingCapacity: true)
    for i in stale..<chunks.count {
      chunks[i].node.geometry = chunks[i].mesh.geometry(material)
    }
    stale = chunks.count
  }
}
