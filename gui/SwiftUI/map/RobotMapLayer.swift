// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

/// The registered SLAM layer, in scene metres. The meshes stay in the scene
/// frame while the one scene camera follows the robot. Changing the view or
/// the sweep height only moves a few nodes along the sight line or in Z.
@MainActor final class RobotMapLayer {
  struct Input {
    let model: RobotMapModel
    let revision: Int
    /// With the robot's free floor, not only its walls and rooms.
    var full = false
  }

  let root = SCNNode()
  let walls = SCNNode(), other = SCNNode(), path = SCNNode(), pose = SCNNode()
  /// The free floor outside the rooms, while the map is laid over in full.
  let floor = SCNNode()
  /// The floor of the robot's rooms, one node per tint.
  let tints = RobotRoomTint.light.map { _ in SCNNode() }
  private var darkTints: Bool?
  private var revision: Int?
  private var full = false
  private var colour: Int?
  private var overhead: Bool?

  /// A small diamond spans nearly one cell. Its tips leave gaps between
  /// adjacent cells and distinguish the map from the square lidar echoes.
  /// Of a 5 cm cell it leaves 4 mm per side, so even a biased tip cannot pass
  /// through a wall that thick in any of the four isometric views.
  static func radius(cellMM: Double) -> Double { cellMM / 2000 * 0.84 }

  init() {
    root.isHidden = true
    for node in [walls, other, path, pose] {
      node.renderingOrder = SceneOrder.map
      root.addChildNode(node)
    }
    for node in tints + [floor] {
      node.renderingOrder = SceneOrder.roomTint
      root.addChildNode(node)
    }
  }

  func update(_ input: Input?, depth: LidarDepth, colour: Int, dark: Bool = false) {
    guard let input, let fit = input.model.fit else {
      if !root.isHidden { root.isHidden = true }
      return
    }
    if root.isHidden { root.isHidden = false }
    let changed = revision != input.revision || full != input.full
    if changed {
      (revision, full) = (input.revision, input.full)
      rebuild(input.model, fit)
    }
    if changed || darkTints != dark || overhead != depth.overhead {
      for (i, node) in tints.enumerated() {
        let material = wash(RobotRoomTint.colour(i + 1, dark: dark), RobotRoomTint.inScene)
        material.readsFromDepthBuffer = depth.testsPoints
        material.writesToDepthBuffer = false
        node.geometry?.materials = [material]
      }
      darkTints = dark
    }
    if changed || self.colour != colour || overhead != depth.overhead {
      for node in [walls, other, path, pose, floor] {
        let material = wash(colour, node === other ? 0.6 : node === floor ? 0.22 : 1)
        material.readsFromDepthBuffer = depth.testsPoints
        material.writesToDepthBuffer = false
        node.geometry?.materials = [material]
      }
      self.colour = colour
      overhead = depth.overhead
    }
    root.simdPosition = SIMD3(0, 0, Float(depth.height))
    let cell = input.model.grid?.cellMM ?? 0
    let point = depth.lift(LidarDepth.pointBias(radius: Self.radius(cellMM: cell)))
    walls.simdPosition = SIMD3<Float>(point)
    other.simdPosition = walls.simdPosition
    pose.simdPosition = SIMD3<Float>(depth.lift(LidarDepth.pointBias(radius: 0.1)))
    path.simdPosition = SIMD3<Float>(depth.lift(LidarDepth.lineBias))
  }

  /// Opacity as the material's transparency: SceneKit adds a colour that
  /// carries its own alpha to what is behind it, and pale paint burns white.
  private func wash(_ rgb: Int, _ alpha: Double) -> SCNMaterial {
    let material = surface(rgb)
    material.transparency = alpha
    return material
  }

  private func rebuild(_ map: RobotMapModel, _ fit: RobotMapFit) {
    typealias XY = SIMD2<Double>
    func vertex(_ xy: XY) -> Vec { Vec(Float(xy.x), Float(xy.y), 0) }
    let forward = XY(cos(fit.rotation), sin(fit.rotation))
    let left = XY(-forward.y, forward.x)
    var solid = Mesh(), faint = Mesh(), line = Mesh(), arrow = Mesh()
    var floors = tints.map { _ in Mesh() }
    if let rooms = map.rooms {
      // One quad per run of a room's cells along a row, not one per cell.
      let half = rooms.cellMM / 2000
      let across = forward * half, up = left * half
      for row in 0..<rooms.height {
        var start = 0
        while start < rooms.width {
          let room = Int(rooms.cells[row * rooms.width + start])
          var end = start + 1
          while end < rooms.width, Int(rooms.cells[row * rooms.width + end]) == room { end += 1 }
          if room > 0 {
            func centre(_ column: Int) -> XY {
              fit.scene(rooms.centreMM(.init(id: room, column: column, row: row, cells: 0)))
            }
            let a = centre(start) - across, b = centre(end - 1) + across
            floors[RobotRoomTint.index(room)].quad(vertex(a - up), vertex(b - up), vertex(b + up), vertex(a + up))
          }
          start = end
        }
      }
    }
    for (node, floor) in zip(tints, floors) { node.geometry = floor.geometry() }
    var free = Mesh()
    if full, let grid = map.grid {
      // As the tints: one quad per run of free cells without a room.
      let half = grid.cellMM / 2000
      let across = forward * half, up = left * half
      for row in 0..<grid.height {
        func isFree(_ column: Int) -> Bool {
          grid.cells[row * grid.width + column] == RobotMapGrid.free
            && (map.rooms?.room(column: column, row: row) ?? 0) == 0
        }
        var start = 0
        while start < grid.width {
          var end = start + 1
          let kind = isFree(start)
          while end < grid.width, isFree(end) == kind { end += 1 }
          if kind {
            let a = fit.scene(grid.centreMM(start, row)) - across
            let b = fit.scene(grid.centreMM(end - 1, row)) + across
            free.quad(vertex(a - up), vertex(b - up), vertex(b + up), vertex(a + up))
          }
          start = end
        }
      }
    }
    floor.geometry = free.geometry()
    if let grid = map.grid {
      let radius = Self.radius(cellMM: grid.cellMM)
      let x = forward * radius, y = left * radius
      func mark(_ mesh: inout Mesh, _ centre: XY) {
        mesh.quad(vertex(centre + x), vertex(centre + y), vertex(centre - x), vertex(centre - y))
      }
      for (i, kind) in grid.cells.enumerated() {
        guard kind == RobotMapGrid.wall || kind == RobotMapGrid.other else { continue }
        let centre = fit.scene(grid.centreMM(i % grid.width, i / grid.width))
        if kind == RobotMapGrid.wall { mark(&solid, centre) } else { mark(&faint, centre) }
      }
    }
    if let first = map.path.first {
      var a = fit.scene(first)
      for mm in map.path.dropFirst() {
        let b = fit.scene(mm)
        line.stroke(a.x, a.y, b.x, b.y, 0.024, 0)
        a = b
      }
    }
    if let p = map.pose, p.valid {
      let centre = fit.scene(XY(p.x, p.y))
      let yaw = p.yaw + fit.rotation
      let d = XY(cos(yaw), sin(yaw)) * 0.1
      let side = XY(-d.y, d.x)
      arrow.quad(
        vertex(centre + d * 1.6), vertex(centre - d + side),
        vertex(centre - d * 0.4), vertex(centre - d - side))
    }
    walls.geometry = solid.geometry()
    other.geometry = faint.geometry()
    path.geometry = line.geometry()
    pose.geometry = arrow.geometry()
  }
}
