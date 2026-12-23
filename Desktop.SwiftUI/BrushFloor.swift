// SPDX-License-Identifier: Apache-2.0
import SceneKit
import SwiftUI
import simd

/// One square of coverage. Row zero of the mask is the low-Y edge
/// (v=0). Neither the number of passes nor the run duration adds triangles.
/// The surface under a marked texel stores the height at the time of passage.
final class BrushTile {
  static let resolution = 256
  static let divisions = 32
  static let bias = 0.005  // metres, above the grid and its wall shading
  typealias Key = SIMD2<Int>
  let key: Key
  let node = SCNNode()
  private(set) var mask = [UInt8](repeating: 0, count: resolution * resolution)
  private(set) var heights = [Float](repeating: -.infinity, count: (divisions + 1) * (divisions + 1))
  private var shapeChanged = true

  init(_ key: Key, span: Double) {
    self.key = key
    node.simdPosition = Vec(Float(key.x) * Float(span), Float(key.y) * Float(span), 0)
    node.simdScale = Vec(Float(span), Float(span), 1)
  }

  /// Two levels for the roller. A repeated stroke at the same place refines
  /// its antialiasing but never builds up to a solid spot.
  func cover(x: Int, y: Int, z: Double, ink: UInt8?) -> Bool {
    let n = Self.resolution, k = y * n + x
    let value = ink.map { max($0, mask[k]) } ?? (mask[k] == 0 ? 1 : 2)
    let changed = value != mask[k]
    mask[k] = value
    let d = Self.divisions
    let i = (y * d / n) * (d + 1) + x * d / n
    let level = Float(z + Self.bias)
    // Share corners between adjacent cells, including a cell just entered.
    // A sub-millimetre bounce must not cause a fresh mesh every frame.
    for j in [i, i + 1, i + d + 1, i + d + 2] where level > heights[j] + 0.0005 {
      heights[j] = level
      shapeChanged = true
    }
    return changed || shapeChanged
  }

  private static let grid: (SCNGeometrySource, SCNGeometryElement) = {
    let d = divisions
    var uv = [CGPoint](), faces = [UInt16]()
    for y in 0...d {
      for x in 0...d {
        uv.append(CGPoint(x: Double(x) / Double(d), y: Double(y) / Double(d)))
        if x < d && y < d {
          let i = UInt16(y * (d + 1) + x), j = i + UInt16(d + 1)
          faces.append(contentsOf: [i, i + 1, j + 1, i, j + 1, j])
        }
      }
    }
    return (SCNGeometrySource(textureCoordinates: uv), SCNGeometryElement(indices: faces, primitiveType: .triangles))
  }()

  func update(material: SCNMaterial, palette: [UInt32]) {
    if shapeChanged {
      let d = Self.divisions
      var vertices = [SCNVector3]()
      for (i, z) in heights.enumerated() {
        let x = Float(i % (d + 1)) / Float(d), y = Float(i / (d + 1)) / Float(d)
        vertices.append(SCNVector3(x, y, z.isFinite ? z : 0))
      }
      let geo = SCNGeometry(sources: [SCNGeometrySource(vertices: vertices), Self.grid.0], elements: [Self.grid.1])
      geo.materials = [material]
      node.geometry = geo
      shapeChanged = false
    }
    let pixels = mask.map { palette[Int($0)] }
    let data = pixels.withUnsafeBytes { Data($0) } as CFData
    guard let provider = CGDataProvider(data: data) else { return }
    let n = Self.resolution
    material.diffuse.contents = CGImage(
      width: n, height: n, bitsPerComponent: 8, bitsPerPixel: 32, bytesPerRow: n * 4,
      space: CGColorSpace(name: CGColorSpace.sRGB)!,
      bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.premultipliedLast.rawValue),
      provider: provider, decode: nil, shouldInterpolate: true, intent: .defaultIntent)
  }
}

/// One sparse tile set per layer. Only the dirty set is visited during a
/// normal frame. Hidden layers still accumulate coverage without GPU uploads.
final class BrushFloor {
  typealias Key = BrushTile.Key
  typealias Point = SIMD3<Double>
  static let across = 16
  let root = SCNNode()
  private(set) var tiles = [Key: BrushTile]()
  private var dirty = Set<Key>()
  private var span = 1.0
  private var scale: Double { Double(BrushTile.resolution) / span }
  private var extent = SIMD2<Int>(repeating: across * BrushTile.resolution)
  private var grid = [UInt8]()
  private var columns = 0
  private var cellPixels = 1.0
  private var look: Look?
  private var palette = [UInt32]()
  private let isSide: Bool

  init(side: Bool) { isSide = side }

  /// Scale once to the whole scene. Even a very long run keeps its first
  /// marks, with at most 16 × 16 tiles. A small scene gets 256 texels/m.
  func fit(_ size: SIMD2<Double>, grid: [UInt8] = [], columns: Int = 0, cell: Double = 1) {
    clear()
    span = max(1, max(size.x, size.y) / Double(Self.across))
    let maxEdge = Self.across * BrushTile.resolution
    extent = SIMD2(min(maxEdge, Int(ceil(size.x * scale))), min(maxEdge, Int(ceil(size.y * scale))))
    self.grid = grid
    self.columns = columns
    cellPixels = cell * scale
  }

  func clear() {
    for tile in tiles.values { tile.node.removeFromParentNode() }
    tiles.removeAll()
    dirty.removeAll()
  }

  private func cover(_ x: Int, _ y: Int, _ z: Double, ink: UInt8? = nil) {
    // A tip can reach through the chassis outline. In a grid scene do
    // not put a top-view mark on a wall or in a gap with no floor.
    if !grid.isEmpty {
      let i = Int((Double(x) + 0.5) / cellPixels), j = Int((Double(y) + 0.5) / cellPixels)
      let k = j * columns + i
      guard i < columns, k < grid.count, grid[k] != 35, grid[k] != 63 else { return }
    }
    let n = BrushTile.resolution
    let key = Key(x / n, y / n)
    let tile: BrushTile
    if let existing = tiles[key] {
      tile = existing
    } else {
      tile = BrushTile(key, span: span)
      tiles[key] = tile
    }
    if tile.cover(x: x - n * key.x, y: y - n * key.y, z: z, ink: ink) { dirty.insert(key) }
  }

  /// Even-odd scan conversion at pixel centres. The two roller segments
  /// can cross on a pivot. A triangle fan would fill the wrong two wedges.
  /// Half-open spans assign each common edge to exactly one pass.
  func band(_ a: Point, _ b: Point, _ c: Point, _ d: Point) {
    let edges = [a, b, c, d, a].map { Point($0.x * scale, $0.y * scale, $0.z) }
    func first(_ x: Double, _ limit: Int) -> Int {
      Int(min(Double(limit), max(0, ceil(x - 0.5))))
    }
    let ys = edges.map(\.y)
    var cuts = [Point]()
    for y in first(ys.min()!, extent.y)..<first(ys.max()!, extent.y) {
      cuts.removeAll(keepingCapacity: true)
      let row = Double(y) + 0.5
      for i in 0..<4 {
        let p = edges[i], q = edges[i + 1]
        if (p.y > row) != (q.y > row) {
          cuts.append(p + (q - p) * ((row - p.y) / (q.y - p.y)))
        }
      }
      cuts.sort { $0.x < $1.x }
      for i in stride(from: 0, to: cuts.count, by: 2) {
        let l = cuts[i], r = cuts[i + 1]
        for x in first(l.x, extent.x)..<first(r.x, extent.x) {
          let t = (Double(x) + 0.5 - l.x) / (r.x - l.x)
          cover(x, y, l.z + t * (r.z - l.z))
        }
      }
    }
  }

  /// A fine round-ended line, two texels across. The width is an ink
  /// weight, independent of the model's physical sweep radius.
  func stroke(_ start: Point, _ end: Point) {
    let p = SIMD2(start.x, start.y) * scale, q = SIMD2(end.x, end.y) * scale
    let delta = q - p, length2 = simd_length_squared(delta)
    guard length2 > 0 else { return }
    func range(_ a: Double, _ b: Double, _ extent: Int) -> Range<Int> {
      let lo = min(Double(extent), max(0, floor(min(a, b) - 1.5)))
      let hi = min(Double(extent), max(0, ceil(max(a, b) + 1.5)))
      return Int(lo)..<Int(hi)
    }
    for y in range(p.y, q.y, extent.y) {
      for x in range(p.x, q.x, extent.x) {
        let offset = SIMD2(Double(x) + 0.5, Double(y) + 0.5) - p
        let t = min(1, max(0, simd_dot(offset, delta) / length2))
        let coverage = min(1, 1.5 - simd_length(offset - delta * t))
        if coverage > 0 {
          cover(x, y, start.z + t * (end.z - start.z), ink: UInt8(ceil(255 * coverage)))
        }
      }
    }
  }

  struct Look: Equatable {
    let dark, overhead: Bool

    /// The macOS tokens have no separate brush opacity. Use the active
    /// control's translucent wash as the amount of floor left visible,
    /// plus a second wash on the first pass.
    var wash: Double { dark ? 0.18 : 0.12 }  // tokens.json mac.btnon
    func opacity(side: Bool, level: Int) -> Double {
      if side { return Double(level) / 255 * (1 - wash) }
      let extra = dark ? 0.10 : wash  // mac.dark.btn, mac.light.btnon
      return level == 0 ? 0 : 1 - wash - (level == 1 ? extra : 0)
    }

    func colours(side: Bool) -> [UInt32] {
      var environment = EnvironmentValues()
      environment.colorScheme = dark ? .dark : .light
      // Mix the green token towards label ink to retain at least 3:1
      // against the scene's room palette even through the first wash.
      let label = Color.primary.resolve(in: environment)
      let ok = Theme.ok.resolve(in: environment)
      let weight: Float = side ? 1 : (dark ? 0.65 : 0.55)
      let colour = SIMD3(ok.red, ok.green, ok.blue) * (1 - weight)
        + SIMD3(label.red, label.green, label.blue) * weight
      return (0...255).map { level in
        let alpha = opacity(side: side, level: level)
        func byte(_ v: Float) -> UInt32 { UInt32(clamping: Int((min(1, max(0, Double(v))) * alpha * 255).rounded())) }
        return byte(colour.x) | byte(colour.y) << 8 | byte(colour.z) << 16 | byte(1) << 24
      }
    }
  }

  func display(_ new: Look, visible: Bool) {
    if root.isHidden == visible { root.isHidden = !visible }
    guard visible else { return }
    if new != look {
      if new.dark != look?.dark {
        palette = new.colours(side: isSide)
        dirty.formUnion(tiles.keys)
      }
      for tile in tiles.values { tile.node.geometry?.firstMaterial?.readsFromDepthBuffer = !new.overhead }
      look = new
    }
    for key in dirty {
      guard let tile = tiles[key] else { continue }
      let material = tile.node.geometry?.firstMaterial ?? SCNMaterial()
      if tile.node.parent == nil {
        material.lightingModel = .constant
        material.blendMode = .alpha
        material.isDoubleSided = true
        material.writesToDepthBuffer = false
        material.readsFromDepthBuffer = !new.overhead
        material.diffuse.mipFilter = .linear
        tile.node.renderingOrder = isSide ? 2 : 1
        root.addChildNode(tile.node)
      }
      tile.update(material: material, palette: palette)
    }
    dirty.removeAll(keepingCapacity: true)
  }
}
