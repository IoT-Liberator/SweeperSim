// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

/// The geometry of a scene and of what is drawn in it.
typealias Vec = SIMD3<Float>
func vec(_ p: SIMD3<Double>) -> Vec { Vec(Float(p.x), Float(p.y), Float(p.z)) }
func vec(_ x: Double, _ y: Double, _ z: Double) -> Vec { Vec(Float(x), Float(y), Float(z)) }

/// Draw calls scale with the number of materials, not with the number of cells.
struct Mesh {
  var vertices = [Vec]()
  var indices = [UInt32]()
  mutating func quad(_ a: Vec, _ b: Vec, _ c: Vec, _ d: Vec) {
    let i = UInt32(vertices.count)
    vertices.append(contentsOf: [a, b, c, d])
    indices.append(contentsOf: [i, i + 1, i + 2, i, i + 2, i + 3])
  }
  mutating func top(_ x: Double, _ y: Double, _ w: Double, _ h: Double, _ z: Double) {
    quad(vec(x, y, z), vec(x + w, y, z), vec(x + w, y + h, z), vec(x, y + h, z))
  }
  mutating func stroke(
    _ x: Double, _ y: Double, _ ex: Double, _ ey: Double, _ width: Double, _ z: Double
  ) {
    stroke(SIMD3(x, y, z), SIMD3(ex, ey, z), width)
  }
  /// A ribbon from `a` to `b`, level across, each end at its own height.
  mutating func stroke(_ a: SIMD3<Double>, _ b: SIMD3<Double>, _ width: Double) {
    let x1 = b.x - a.x
    let y1 = b.y - a.y
    let len = hypot(x1, y1)
    if len == 0 { return }
    let side = SIMD3(-y1, x1, 0) * (width / (2 * len))
    quad(vec(a + side), vec(a - side), vec(b - side), vec(b + side))
  }
  func geometry(_ mat: SCNMaterial? = nil) -> SCNGeometry? {
    guard !vertices.isEmpty else { return nil }
    let source = SCNGeometrySource(
      data: vertices.withUnsafeBytes { Data($0) },
      semantic: .vertex, vectorCount: vertices.count, usesFloatComponents: true,
      componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0,
      dataStride: MemoryLayout<Vec>.stride)
    let geo = SCNGeometry(
      sources: [source], elements: [SCNGeometryElement(indices: indices, primitiveType: .triangles)]
    )
    if let mat { geo.materials = [mat] }
    return geo
  }
  func add(to root: SCNNode, _ rgb: Int, _ alpha: Double = 1) {
    if let geo = geometry(surface(rgb, alpha)) { root.addChildNode(SCNNode(geometry: geo)) }
  }
}

/// The scene's own mesh, from its display file: triangles in map metres,
/// already transformed from the modelling coordinate system and with the
/// upper storey compressed for the cutaway, one material per colour.
func makeMeshNode(_ view: MeshView) -> SCNNode {
  let root = SCNNode()
  for key in view.groups.keys.sorted() {
    guard let color = Int(key), let values = view.groups[key] else { continue }
    var faces = Mesh()
    for i in stride(from: 0, to: values.count - values.count % 9, by: 3) {
      faces.indices.append(UInt32(faces.vertices.count))
      faces.vertices.append(Vec(values[i], values[i + 1], values[i + 2]))
    }
    faces.add(to: root, color)
  }
  return root
}

/// The scene's drawing: a mesh as the robots have them, in map metres, lit as a
/// robot is. Faces turned away are not drawn, so that a wall with one face does
/// not hide the room behind it. What is seen through comes after everything
/// solid and hides nothing.
@MainActor func makeDrawingNode(_ drawing: RobotMesh.Half) -> SCNNode {
  let root = SCNNode()
  for node in RobotNodes(drawing, fittedAtStart: [], accent: .white, artwork: nil).bones.values {
    root.addChildNode(node)
  }
  root.enumerateHierarchy { node, _ in
    if let material = node.geometry?.firstMaterial, material.transparency < 1 {
      material.writesToDepthBuffer = false
      node.renderingOrder = SceneOrder.seeThrough
    }
  }
  return root
}

/// Static cutaway mesh: a grid scene gives occupancy only. All displayed elevations,
/// finishes and the floor grid are presentation choices, separate from sensing.
/// A scene whose mesh has a drawing, or a display file matching its grid,
/// shows that instead.
@MainActor func makeSceneNode(_ sceneFile: SceneFile, _ theme: SceneTheme) -> SCNNode {
  if let drawing = sceneFile.drawing { return makeDrawingNode(drawing) }
  if let view = sceneFile.meshView { return makeMeshNode(view) }
  let root = SCNNode()
  let cells = Array(sceneFile.grid.utf8)
  let w = sceneFile.width
  let h = sceneFile.height
  let c = sceneFile.cell
  let top = 0.32
  var caps = Mesh()
  var left = Mesh()
  var right = Mesh()
  var rim = Mesh()
  var grid = Mesh()
  var shade = Mesh()
  var rooms = [UInt8: Mesh]()
  func cell(_ x: Int, _ y: Int) -> UInt8 {
    x >= 0 && y >= 0 && x < w && y < h ? cells[y * w + x] : 63
  }
  // Merge uninterrupted spans. Exposed walls get vertical faces only at
  // boundaries. Segment transitions on a flat floor never create a wall.
  for j in 0..<h {
    var i = 0
    while i < w {
      let tile = cell(i, j)
      let x = Double(i) * c
      let y = Double(j) * c
      let start = i
      repeat { i += 1 } while i < w && cell(i, j) == tile
      let width = Double(i - start) * c
      if tile == 63 { continue }
      if tile == 35 {
        caps.top(x, y, width, c, top)
      } else {
        rooms[tile, default: Mesh()].top(x, y, width, c, 0)
        if j % 10 == 0 { grid.top(x, y, width, 0.008, 0.002) }
        for k in start..<i where k % 10 == 0 { grid.top(Double(k) * c, y, 0.008, c, 0.002) }
      }
      for k in start..<i {
        for (di, dj) in [(-1, 0), (1, 0), (0, 1), (0, -1)] {
          let next = cell(k + di, j + dj)
          guard next != tile, next != 35 else { continue }
          let xx = Double(k) * c + (di == 1 ? c : 0)
          let yy = y + (dj == 1 ? c : 0)
          let ex = xx + (di == 0 ? c : 0)
          let ey = yy + (dj == 0 ? c : 0)
          if next == 63 { rim.quad(vec(xx, yy, -0.17), vec(ex, ey, -0.17), vec(ex, ey, 0), vec(xx, yy, 0)) }
          if tile == 35 {
            let a = vec(xx, yy, 0)
            let b = vec(ex, ey, 0)
            let cc = vec(ex, ey, top)
            let d = vec(xx, yy, top)
            if di != 0 { left.quad(a, b, cc, d) } else { right.quad(a, b, cc, d) }
            if next != 63 {
              shade.quad(
                vec(xx, yy, 0.004), vec(ex, ey, 0.004),
                vec(ex + Double(di) * 0.065, ey + Double(dj) * 0.065, 0.004),
                vec(xx + Double(di) * 0.065, yy + Double(dj) * 0.065, 0.004))
            }
          }
        }
      }
    }
  }
  var background = Mesh()
  for i in -28...42 {
    background.top(Double(i), -28, 0.009, 70, -0.21)
    background.top(-28, Double(i), 70, 0.009, -0.21)
  }
  background.add(to: root, theme.void)
  let colors = theme.rooms
  for (key, m) in rooms {
    m.add(to: root, key >= 65 && key <= 74 ? colors[Int(key) - 65] : theme.defaultRoom)
  }
  grid.add(to: root, theme.grid, theme.gridAlpha)
  shade.add(to: root, theme.shade, theme.shadeAlpha)
  rim.add(to: root, theme.rim)
  right.add(to: root, theme.wallRight)
  left.add(to: root, theme.wallLeft)
  caps.add(to: root, theme.wallCap)
  if let e = sceneFile.edge {
    var lip = Mesh()
    var tread = Mesh()
    lip.stroke(e[0], e[1], e[2], e[3], 0.045, 0.026)
    lip.add(to: root, theme.lip)
    tread.top(e[0] - 0.30, e[3], 0.30, e[1] - e[3], 0.007)
    tread.add(to: root, theme.tread)
  }
  return root
}

/// Dock marker: a small charging station icon on the floor.
/// Rendered at [x, y] with yaw indicating the direction the robot approaches from.
/// Assumption: dock face width 0.20 m, body depth 0.14 m — stylised, not measured.
func dockNode(_ dock: [Double]) -> SCNNode {
  guard dock.count >= 3 else { return SCNNode() }
  let root = SCNNode()
  root.name = "dockMarker"
  let dx = dock[0]
  let dy = dock[1]
  let yaw = dock[2]
  let cos_y = cos(yaw)
  let sin_y = sin(yaw)
  // Helper: rotate a local offset and add to dock origin.
  func world(_ lx: Double, _ ly: Double) -> (Double, Double) {
    (dx + lx * cos_y - ly * sin_y, dy + lx * sin_y + ly * cos_y)
  }
  let z: Double = 0.004
  var base = Mesh()
  // Dock platform rectangle: 0.20 m wide × 0.14 m deep (local X=approach axis, Y=lateral)
  let hw = 0.10
  let hd = 0.07
  let (ax, ay) = world(-hd, -hw)
  let (bx, by) = world(-hd,  hw)
  let (cx, cy) = world( hd,  hw)
  let (ex, ey) = world( hd, -hw)
  base.quad(vec(ax, ay, z), vec(bx, by, z), vec(cx, cy, z), vec(ex, ey, z))
  base.add(to: root, 0xffcc44, 0.85)
  // Charging contacts strip (front face)
  var contacts = Mesh()
  let (fx, fy) = world(hd, -0.065)
  let (gx, gy) = world(hd,  0.065)
  contacts.stroke(fx, fy, gx, gy, 0.015, z + 0.002)
  contacts.add(to: root, 0xffffff, 0.9)
  // Arrow showing docking direction
  var arrow = Mesh()
  let (tip1, tip2) = (world(0.055, 0.0), world(-0.055, 0.0))
  arrow.stroke(tip1.0, tip1.1, tip2.0, tip2.1, 0.009, z + 0.003)
  arrow.add(to: root, 0xff8800, 0.9)
  return root
}

/// What moves with the robot in the scene: the place of its model, then the
/// heading arrow. Without a readable description only the arrow is drawn.
func sceneRobot(_ geometry: RobotGeometry?) -> SCNNode {
  let root = SCNNode()
  root.name = "robot"
  // The node stands at the pose, the drive axle; the model's origin is the shell's centre.
  let ahead = geometry.map { Double($0.shellCentre(x: 0, y: 0, yaw: 0).x) } ?? 0
  let body = SCNNode()
  body.simdPosition = vec(ahead, 0, 0)
  root.addChildNode(body)
  var arrow = Mesh()
  arrow.quad(vec(0.31 + ahead, 0, 0.10), vec(0.202 + ahead, 0.061, 0.10), vec(0.221 + ahead, 0, 0.10), vec(0.202 + ahead, -0.061, 0.10))
  arrow.add(to: root, 0xffbd59)
  root.enumerateHierarchy { node, _ in node.renderingOrder = SceneOrder.robot }
  return root
}
