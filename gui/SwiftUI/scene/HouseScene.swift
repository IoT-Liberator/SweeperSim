// SPDX-License-Identifier: Apache-2.0
import QuartzCore
import SceneKit
import SwiftUI
import simd

/// Orthographic camera: +Z up, metres in the same frame as the Rust scanner.
/// Also used for screen-space labels and inverse picking onto the floor.
struct SceneProjection {
  let size: CGSize
  var center: CGPoint
  let azimuth, elevation, span: Double
  /// The camera is centred on the robot (the pose it was made with).
  let follows: Bool
  init(
    sceneFile: SceneFile, size: CGSize, pose: [Double], quarter: Int, overhead: Bool, zoom: Double,
    pan: CGSize, follow: Bool, fixedCentre: SIMD2<Double>? = nil
  ) {
    self.size = size
    follows = follow
    let a = overhead ? 0.0 : Double.pi / 4 + Double(quarter) * Double.pi / 2
    let e = overhead ? Double.pi / 2 : atan(1 / sqrt(2.0))
    let w = Double(sceneFile.width) * sceneFile.cell
    let h = Double(sceneFile.height) * sceneFile.cell
    let spanX = w * abs(cos(a)) + h * abs(sin(a))
    let spanY = (w * abs(sin(a)) + h * abs(cos(a))) * sin(e) + 0.4
    let aspect = max(size.width, 1) / max(size.height, 1)
    let extent = max(spanY, spanX / aspect) * 1.045
    span = (follow || fixedCentre != nil ? max(4.5, 6.6 / aspect) : extent) / zoom
    azimuth = a
    elevation = e
    let unit = span / max(1, size.height)
    let dx = -pan.width * unit
    let dy = pan.height * unit / sin(e)
    center = CGPoint(
      x: (follow ? pose[0] : fixedCentre?.x ?? w / 2) + dx * cos(a) - dy * sin(a),
      y: (follow ? pose[1] : fixedCentre?.y ?? h / 2) + dx * sin(a) + dy * cos(a))
  }
  var px: Double { max(size.height, 1) / span }
  /// The same view with its centre moved by `dx`, `dy` scene metres: where
  /// the camera is while it follows a robot that is not where it was sampled.
  func shifted(dx: Double, dy: Double) -> SceneProjection {
    var camera = self
    camera.center.x += dx
    camera.center.y += dy
    return camera
  }
  func project(_ x: Double, _ y: Double, _ z: Double = 0) -> CGPoint {
    let a = azimuth
    let e = elevation
    let dx = x - center.x
    let dy = y - center.y
    return CGPoint(
      x: size.width / 2 + px * (cos(a) * dx + sin(a) * dy),
      y: size.height / 2 - px * ((-sin(a) * dx + cos(a) * dy) * sin(e) + cos(e) * z))
  }
  var matrix: simd_float4x4 {
    let a = Float(azimuth)
    let e = Float(elevation)
    let right = SIMD4<Float>(cos(a), sin(a), 0, 0)
    let up = SIMD4<Float>(-sin(a) * sin(e), cos(a) * sin(e), cos(e), 0)
    let back = SIMD4<Float>(sin(a) * cos(e), -cos(a) * cos(e), sin(e), 0)
    let eye = SIMD4<Float>(Float(center.x), Float(center.y), 0, 1) + back * 40
    return simd_float4x4(columns: (right, up, back, eye))
  }
}

private func paint(_ rgb: Int, _ alpha: Double = 1) -> NSColor {
  NSColor(
    srgbRed: CGFloat(rgb >> 16) / 255, green: CGFloat((rgb >> 8) & 255) / 255,
    blue: CGFloat(rgb & 255) / 255, alpha: alpha)
}

func surface(_ rgb: Int, _ alpha: Double = 1) -> SCNMaterial {
  let m = SCNMaterial()
  m.lightingModel = .constant
  m.diffuse.contents = paint(rgb, alpha)
  m.isDoubleSided = true
  m.writesToDepthBuffer = alpha == 1
  return m
}

/// The colours of the scene and of what is drawn over it. The night set is
/// the one the scene always had; the day set is its light counterpart, with
/// the data colours dark enough to stand out from the floor (3:1 and more).
struct SceneTheme {
  var background, void, defaultRoom, grid, shade, rim, wallRight, wallLeft, wallCap: Int
  var gridAlpha, shadeAlpha: Double
  var rooms: [Int]
  var lip, tread: Int
  /// Lidar: older rays, recent rays, newest ray, echo points, trail, the
  /// translucent fan, the ring round the robot.
  var rayOld, rayNear, rayNewest, hit, trail, fan, ring: Int
  var rayOldAlpha, rayNearAlpha, fanAlpha: Double

  static let night = SceneTheme(
    background: 0x142234, void: 0x243548, defaultRoom: 0x455b70, grid: 0xa7c8e3,
    shade: 0x1b2f48, rim: 0x24374b, wallRight: 0x7991ab, wallLeft: 0x4e6987, wallCap: 0xc3d3e2,
    gridAlpha: 0.24, shadeAlpha: 0.42,
    rooms: [
      0x52667c, 0x4e6378, 0x485b70, 0x355868, 0x566879, 0x405e71, 0x54667b, 0x50687c, 0x43576d,
      0x526478,
    ],
    lip: 0xff484f, tread: 0x522940,
    rayOld: 0x24f5da, rayNear: 0x5effee, rayNewest: 0xffffff, hit: 0xffbf55, trail: 0x3da4ff,
    fan: 0x35ffee, ring: 0x66fff1, rayOldAlpha: 0.30, rayNearAlpha: 0.68, fanAlpha: 0.13)

  static let day = SceneTheme(
    background: 0xe9eef4, void: 0xd3dce6, defaultRoom: 0xd9e2ec, grid: 0x6f86a0,
    shade: 0x8095ad, rim: 0xaab9c9, wallRight: 0x93a6ba, wallLeft: 0x7c92a9, wallCap: 0x586c82,
    gridAlpha: 0.22, shadeAlpha: 0.30,
    rooms: [
      0xdfe7ef, 0xdbe5ee, 0xd6e0ea, 0xd2e4e8, 0xdce3ec, 0xd5e4ea, 0xdde5ee, 0xdae4ed, 0xd4dde8,
      0xdfe6ee,
    ],
    lip: 0xd62839, tread: 0xe3c4cf,
    rayOld: 0x0b8a7e, rayNear: 0x0a7a70, rayNewest: 0x064e48, hit: 0xc2570a, trail: 0x0a5fd0,
    fan: 0x0b8a7e, ring: 0x0a7a70, rayOldAlpha: 0.35, rayNearAlpha: 0.75, fanAlpha: 0.12)
}

typealias Vec = SIMD3<Float>
private func vec(_ p: SIMD3<Double>) -> Vec { Vec(Float(p.x), Float(p.y), Float(p.z)) }
private func v(_ x: Double, _ y: Double, _ z: Double) -> Vec { Vec(Float(x), Float(y), Float(z)) }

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
    quad(v(x, y, z), v(x + w, y, z), v(x + w, y + h, z), v(x, y + h, z))
  }
  mutating func stroke(
    _ x: Double, _ y: Double, _ ex: Double, _ ey: Double, _ width: Double, _ z: Double
  ) {
    let x1 = ex - x
    let y1 = ey - y
    let len = hypot(x1, y1)
    if len == 0 { return }
    let dx = -y1 * width / (2 * len)
    let dy = x1 * width / (2 * len)
    quad(v(x + dx, y + dy, z), v(x - dx, y - dy, z), v(ex - dx, ey - dy, z), v(ex + dx, ey + dy, z))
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
private func makeMeshNode(_ view: MeshView) -> SCNNode {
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

/// Static cutaway mesh: a grid scene gives occupancy only. All displayed elevations,
/// finishes and the floor grid are presentation choices, separate from sensing.
/// A scene whose mesh has a display file matching its grid shows that mesh
/// instead.
private func makeSceneNode(_ sceneFile: SceneFile, _ theme: SceneTheme) -> SCNNode {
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
          if next == 63 { rim.quad(v(xx, yy, -0.17), v(ex, ey, -0.17), v(ex, ey, 0), v(xx, yy, 0)) }
          if tile == 35 {
            let a = v(xx, yy, 0)
            let b = v(ex, ey, 0)
            let cc = v(ex, ey, top)
            let d = v(xx, yy, top)
            if di != 0 { left.quad(a, b, cc, d) } else { right.quad(a, b, cc, d) }
            if next != 63 {
              shade.quad(
                v(xx, yy, 0.004), v(ex, ey, 0.004),
                v(ex + Double(di) * 0.065, ey + Double(dj) * 0.065, 0.004),
                v(xx + Double(di) * 0.065, yy + Double(dj) * 0.065, 0.004))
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
/// Assumption: dock face width ~0.17 m, body depth ~0.12 m — stylised, not measured.
private func dockNode(_ dock: [Double]) -> SCNNode {
  guard dock.count >= 3 else { return SCNNode() }
  let root = SCNNode()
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
  base.quad(v(ax, ay, z), v(bx, by, z), v(cx, cy, z), v(ex, ey, z))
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

func houseRobot(_ geometry: RobotGeometry?) -> SCNNode {
  let root = SCNNode()
  func disk(_ radius: Double, _ height: Double, _ z: Double, _ color: Int, _ x: Double = 0) {
    let body = SCNCylinder(radius: radius, height: height)
    body.radialSegmentCount = 64
    body.materials = [surface(color)]
    let node = SCNNode(geometry: body)
    node.simdEulerAngles.x = .pi / 2
    node.simdPosition = v(x, 0, z)
    root.addChildNode(node)
  }
  // Without a readable description only the heading arrow is drawn.
  let radius = geometry?.radius ?? 0
  // The node stands at the pose, the drive axle; the shell is centred on the origin.
  let ahead = geometry.map { Double($0.shellCentre(x: 0, y: 0, yaw: 0).x) } ?? 0
  if geometry != nil {
    disk(radius, 0.064, 0.036, 0x162b42, ahead)
    disk(radius - 0.0015, 0.019, 0.058, 0xd4e1f1, ahead)
    disk(radius - 0.0075, 0.009, 0.072, 0xffffff, ahead)
  }
  if let lidar = geometry?.lidar, let turret = lidar.turretRadius {
    disk(turret + 0.008, 0.014, 0.083, 0x284464, lidar.position[0] + ahead)
    disk(turret, 0.0065, 0.09325, 0xff754b, lidar.position[0] + ahead)
  }
  var arrow = Mesh()
  arrow.quad(v(0.31 + ahead, 0, 0.10), v(0.202 + ahead, 0.061, 0.10), v(0.221 + ahead, 0, 0.10), v(0.202 + ahead, -0.061, 0.10))
  arrow.add(to: root, 0xffbd59)
  return root
}

/// World-space presentation only. The run's trail is already thinned by shape
/// (`LinuxTrail`, at most `LinuxTrail.limit` points), so it is drawn as it is:
/// resampling it by index would join points metres apart with straight
/// diagonals. A longer source (the bench's own history) keeps a full-resolution
/// recent part and samples the older part at a stable, chunk-aligned boundary.
/// At most `segmentLimit` segments in `segmentLimit / chunkSize` meshes; the
/// per-frame work is bounded by that, not by the length of the run.
enum TrailPresentation {
  static let chunkSize = 256
  static let segmentLimit = LinuxTrail.limit
  static let recentSegments = 2048
  static let olderSegments = segmentLimit - recentSegments - chunkSize

  static func points(_ source: [CGPoint]) -> [CGPoint] {
    guard source.count > segmentLimit + 1 else { return source }
    let boundary = (source.count - 1 - recentSegments) / chunkSize * chunkSize
    var result = [CGPoint]()
    result.reserveCapacity(segmentLimit + 1)
    // Keep the first point and let the full-resolution suffix supply the
    // boundary and final points. Never walk the entire historical prefix.
    for i in 0..<olderSegments {
      result.append(source[i * boundary / olderSegments])
    }
    result.append(contentsOf: source[boundary...])
    return result
  }
}

/// Places what moves with the robot, once per rendered frame: the chassis,
/// the ring round it, the end of the trail, the follow camera and the
/// scanner's beam. It is SceneKit's render-loop delegate and `apply` runs only
/// from `renderer(_:updateAtTime:)`, on the render thread, for every frame
/// SceneKit draws (continuous or on demand): it is the one writer of these
/// nodes' position, orientation, transform and geometry. `drawFrame` (main
/// thread) only hands over a `Config` with `configure` and, when idle,
/// requests a frame. `apply` reads the pose from `PoseSource` (which locks)
/// and writes inside one transaction, so a frame never has the chassis and its
/// ring or tail in different places. The sample-rate layers (rays, hits, fan,
/// stored trail) are written by `drawFrame` alone.
private final class FrameDriver: NSObject, SCNSceneRendererDelegate, @unchecked Sendable {
  struct Config {
    /// The camera as the view computed it, for the pose it was sampled at.
    var camera = matrix_identity_float4x4
    var brushSamples: BrushSamples?
    var follows = false
    var sample = SIMD2<Double>.zero
    /// The last stored trail point, to draw the trail on to the robot.
    var tailStart: SIMD2<Double>?
    var trailWidth = 0.017
    var tailMaterial: SCNMaterial?
    /// The scanner's beam at the head's true angle, with the length the
    /// last sweep measured in that direction.
    var showBeam = false
    var beamMaterial: SCNMaterial?
    var beamWidth = 0.01
    var lengths = [Float]()
    /// Set once `drawFrame` has given the camera and the sample it was made for.
    var configured = false
    /// The sweep's height when the snapshot has none, and the lift towards
    /// the camera that every lidar vertex gets (see LidarDepth).
    var lensHeight = LidarDepth.assumedHeight
    var lift = SIMD3<Double>.zero
  }

  private let chassis, lens, ring, tail, beam: SCNNode
  private let lock = NSLock()
  private var config = Config()
  private var source: PoseSource?
  private var settling = false
  private var onSettle: (@Sendable () -> Void)?

  init(chassis: SCNNode, lens: SCNNode, ring: SCNNode, tail: SCNNode, beam: SCNNode) {
    self.chassis = chassis
    self.lens = lens
    self.ring = ring
    self.tail = tail
    self.beam = beam
  }

  /// The next frame that finds nothing moving reports it again.
  func rearm() {
    lock.lock()
    settling = false
    lock.unlock()
  }

  func configure(_ new: Config, source: PoseSource?, onSettle: @escaping @Sendable () -> Void) {
    lock.lock()
    config = new
    self.source = source
    self.onSettle = onSettle
    settling = false
    lock.unlock()
  }

  /// Put everything in its place for `now`; whether anything still moves.
  /// Called only by `renderer(_:updateAtTime:)` (the render thread), never
  /// from the main thread, and not under a lock: the main thread's
  /// `SCNTransaction.commit` waits for the lock the render thread holds
  /// while it calls the delegate.
  private func apply(at now: Double) -> Bool {
    lock.lock()
    let c = config
    let source = source
    lock.unlock()
    if !c.configured { return source?.moving(at: now, beam: c.showBeam) ?? false }
    // One presented state feeds every layer of the frame, and the overlays
    // SwiftUI draws over it (see FrameLayout).
    let shown = source?.shown(at: now, beam: c.showBeam)
    source?.record(shown)
    if let t = shown?.truth { c.brushSamples?.record(t) }
    let layout = FrameLayout(shown: shown, sample: c.sample, follows: c.follows)
    let x = layout.ring.x
    let y = layout.ring.y
    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    chassis.simdPosition = vec(layout.chassis)  // `z` counts from the scene's floor
    if let shown {
      let turn = simd_quatf(angle: Float(shown.yaw), axis: Vec(0, 0, 1))
      let tilt = simd_quatf(angle: Float(shown.pitch), axis: Vec(0, 1, 0))
        * simd_quatf(angle: Float(shown.roll), axis: Vec(1, 0, 0))
      chassis.simdOrientation = turn * tilt
    }
    ring.simdPosition = v(x, y, 0)
    // The camera is written here and nowhere else, from the same presented
    // state as the chassis, in the same transaction.
    var m = c.camera
    m.columns.3.x += Float(layout.cameraShift.x)
    m.columns.3.y += Float(layout.cameraShift.y)
    lens.simdTransform = m
    var mesh = Mesh()
    if let start = c.tailStart, hypot(x - start.x, y - start.y) < 1 {
      mesh.stroke(start.x, start.y, x, y, c.trailWidth, 0.018)
    }
    tail.geometry = c.tailMaterial.flatMap { mesh.geometry($0) }
    var beamMesh = Mesh()
    if c.showBeam, let head = shown?.head, head.bins > 0, !c.lengths.isEmpty {
      let length = Double(c.lengths[min(c.lengths.count - 1, Int(head.bin.rounded()) % head.bins)])
      let bearing = shown.map { $0.yaw + head.bearing } ?? 0
      let (dy, dx) = sin_cos(bearing)
      if length > 0.15 {
        beamMesh.stroke(
          head.x + 0.15 * dx + c.lift.x, head.y + 0.15 * dy + c.lift.y,
          head.x + length * dx + c.lift.x, head.y + length * dy + c.lift.y,
          c.beamWidth, (shown?.lensZ ?? c.lensHeight) + c.lift.z)
      }
    }
    beam.geometry = c.beamMaterial.flatMap { beamMesh.geometry($0) }
    SCNTransaction.commit()
    return source?.moving(at: now, beam: c.showBeam) ?? false
  }

  func renderer(_ renderer: SCNSceneRenderer, updateAtTime time: TimeInterval) {
    if apply(at: CACurrentMediaTime()) { return }
    lock.lock()
    let post = settling ? nil : onSettle
    settling = true
    lock.unlock()
    post?()
  }
}

private func sin_cos(_ a: Double) -> (Double, Double) { (sin(a), cos(a)) }

@MainActor private final class MapRenderer: SCNView {
  private let lens = SCNNode(), chassis: SCNNode
  private let robotMap = RobotMapLayer()
  private let skins = SoftSkinLayer()
  private weak var brushes: BrushLayer?
  private let layers = (0..<7).map { _ in SCNNode() }
  private var materials: [SCNMaterial]
  private var theme: SceneTheme
  private var sceneFile: SceneFile
  private var sceneNode = SCNNode()
  private var dockMarker: SCNNode?

  /// The trail's colour follows what is behind it (`SceneBackdrop`).
  private static func layerMaterials(_ t: SceneTheme, mesh: Bool) -> [SCNMaterial] {
    let m = [
      surface(t.rayOld, t.rayOldAlpha), surface(t.rayNear, t.rayNearAlpha), surface(t.rayNewest),
      surface(t.hit), surface(SceneBackdrop(theme: t, mesh: mesh).trail), surface(t.fan, t.fanAlpha), surface(t.ring),
    ]
    // The ring is drawn over everything. The echo points read the depth
    // buffer in the oblique view (drawFrame switches that off from above) and
    // write none; they were drawn over everything before.
    m[3].writesToDepthBuffer = false
    m[6].readsFromDepthBuffer = false
    m[6].writesToDepthBuffer = false
    return m
  }
  private struct TrailChunk {
    let node = SCNNode()
    var points = [CGPoint]()
  }
  private var trailChunks = [TrailChunk]()
  private var trailWidth: Double?
  private let tail = SCNNode(), beam = SCNNode()
  private let driver: FrameDriver
  private var source: PoseSource?
  private var continuous = false
  private var beamShown = false
  private var onScreen = true
  private var watch: Timer?

  init(sceneFile: SceneFile, theme: SceneTheme, geometry: RobotGeometry?) {
    chassis = houseRobot(geometry)
    self.sceneFile = sceneFile
    self.theme = theme
    materials = Self.layerMaterials(theme, mesh: sceneFile.meshView != nil)
    driver = FrameDriver(chassis: chassis, lens: lens, ring: layers[6], tail: tail, beam: beam)
    super.init(
      frame: .zero,
      options: [SCNView.Option.preferredRenderingAPI.rawValue: SCNRenderingAPI.metal.rawValue])
    scene = SCNScene()
    backgroundColor = paint(theme.background)
    antialiasingMode = .multisampling4X
    rendersContinuously = false
    delegate = driver
    lens.camera = SCNCamera()
    lens.camera?.usesOrthographicProjection = true
    lens.camera?.zNear = 0.1
    lens.camera?.zFar = 90
    let root = scene!.rootNode
    root.addChildNode(lens)
    pointOfView = lens
    sceneNode = makeSceneNode(sceneFile, theme)
    root.addChildNode(sceneNode)
    skins.show(sceneFile.softPreview, in: root)
    // Add the dock marker if the scene places a dock.
    if let dock = sceneFile.dock {
      let marker = dockNode(dock)
      root.addChildNode(marker)
      dockMarker = marker
    }
    root.addChildNode(chassis)
    root.addChildNode(robotMap.root)
    for (i, n) in layers.enumerated() {
      n.renderingOrder = [3, 4, 5, 7, 1, 2, 6][i]
      root.addChildNode(n)
    }
    // The end of the trail and the live beam are drawn by the frame driver.
    tail.renderingOrder = layers[4].renderingOrder
    layers[4].addChildNode(tail)
    beam.renderingOrder = layers[2].renderingOrder
    layers[2].addChildNode(beam)
  }
  required init?(coder: NSCoder) { fatalError("Use init(sceneFile:theme:geometry:)") }

  /// Another scene was chosen: its scene and dock replace the old ones; the
  /// trail starts again.
  func show(_ newSceneFile: SceneFile) {
    guard newSceneFile.source != sceneFile.source else { return }
    let meshChanged = (sceneFile.meshView != nil) != (newSceneFile.meshView != nil)
    sceneFile = newSceneFile
    // The other kind of scene has other floors behind the trail.
    if meshChanged { materials = Self.layerMaterials(theme, mesh: sceneFile.meshView != nil) }
    let root = scene!.rootNode
    skins.show(sceneFile.softPreview, in: root)
    sceneNode.removeFromParentNode()
    sceneNode = makeSceneNode(sceneFile, theme)
    root.insertChildNode(sceneNode, at: 0)
    dockMarker?.removeFromParentNode()
    dockMarker = nil
    if let dock = sceneFile.dock {
      let marker = dockNode(dock)
      root.addChildNode(marker)
      dockMarker = marker
    }
    for chunk in trailChunks { chunk.node.removeFromParentNode() }
    trailChunks = []
    trailWidth = nil
  }

  /// The window changed between light and dark: the scene, the layer
  /// materials and the trail are rebuilt in the other set of colours.
  func apply(theme new: SceneTheme, in view: SceneViewport) {
    guard new.background != theme.background else { return }
    theme = new
    backgroundColor = paint(new.background)
    let root = scene!.rootNode
    sceneNode.removeFromParentNode()
    sceneNode = makeSceneNode(sceneFile, new)
    root.insertChildNode(sceneNode, at: 0)
    materials = Self.layerMaterials(new, mesh: sceneFile.meshView != nil)
    for chunk in trailChunks { chunk.node.removeFromParentNode() }
    trailChunks = []
    trailWidth = nil
  }

  private func updateTrail(_ source: [CGPoint], scale: Double) {
    let points = TrailPresentation.points(source)
    let size = TrailPresentation.chunkSize
    let segments = max(0, points.count - 1)
    let count = (segments + size - 1) / size
    let width = max(0.017, scale * 2.7)
    let widthChanged = trailWidth != width
    trailWidth = width

    // A reset or shorter replacement removes stale geometry immediately.
    // Every chunk comes solely from the current snapshot, never a cached tail.
    while trailChunks.count > count {
      trailChunks.removeLast().node.removeFromParentNode()
    }
    while trailChunks.count < count {
      let chunk = TrailChunk()
      chunk.node.renderingOrder = layers[4].renderingOrder
      layers[4].addChildNode(chunk.node)
      trailChunks.append(chunk)
    }

    for i in trailChunks.indices {
      let start = i * size
      // Adjacent chunks share one endpoint, not a segment. Compare actual
      // samples so equal-length replacements and producer compaction work too.
      let samples = points[start...min(start + size, segments)]
      if !widthChanged && samples.elementsEqual(trailChunks[i].points) { continue }
      var mesh = Mesh()
      mesh.vertices.reserveCapacity((samples.count - 1) * 4)
      mesh.indices.reserveCapacity((samples.count - 1) * 6)
      for (a, b) in zip(samples, samples.dropFirst()) {
        mesh.stroke(a.x, a.y, b.x, b.y, width, 0.018)
      }
      trailChunks[i].points = Array(samples)
      trailChunks[i].node.geometry = mesh.geometry(materials[4])
    }
  }

  /// Render continuously, redrawing at the display's rate with no help from
  /// SwiftUI, only while something on screen moves; otherwise on demand.
  private func setContinuous(_ on: Bool) {
    guard on != continuous else { return }
    continuous = on
    rendersContinuously = on
    isPlaying = on
    if !on { needsDisplay = true }
  }

  /// The render loop found nothing moving: back to drawing on demand, unless
  /// something started moving in the meantime.
  private func settle() {
    guard continuous else { return }
    if source?.moving(beam: beamShown) == true {
      driver.rearm()
      return
    }
    setContinuous(false)
  }

  /// A cheap look, 20 times a second, at whether the run began to move the
  /// robot (or turn the beam) while the view was idle.
  private func poll() {
    if onScreen, skins.refresh(), !continuous { needsDisplay = true }
    guard onScreen, !continuous, source?.moving(beam: beamShown) == true else { return }
    setContinuous(true)
  }

  /// Whether the scene is on screen; one that is not stops rendering.
  func show(onScreen on: Bool) {
    onScreen = on
    if !on {
      brushes?.suspend()
      setContinuous(false)
      watch?.invalidate()
      watch = nil
    }
  }

  private func watching(_ source: PoseSource?) {
    self.source = source
    if source == nil && skins.reader == nil {
      setContinuous(false)
      watch?.invalidate()
      watch = nil
    } else if watch == nil {
      watch = Timer.scheduledTimer(withTimeInterval: 0.05, repeats: true) { [weak self] timer in
        Task { @MainActor in
          guard let self else { return timer.invalidate() }
          self.poll()
        }
      }
    }
  }

  func drawFrame(_ view: SceneViewport) {
    let cam = view.camera
    let pose = view.pose
    let scale = 1 / cam.px
    skins.reader = sceneFile.softPreview == nil ? nil : view.softReader
    watching(view.source)
    let now = CACurrentMediaTime()
    let shown = view.source?.shown(at: now, beam: view.showRays)
    let live = view.showRays && shown?.head != nil
    beamShown = live
    var lengths = [Float]()
    if live, let bins = shown?.head?.bins, bins > 0 {
      lengths = Array(repeating: 0, count: bins)
      for r in view.history.beams where r.bin >= 0 && r.bin < bins {
        lengths[r.bin] = Float(hypot(r.x - r.ox, r.y - r.oy))
      }
    }
    // The sweep's height, and the move that lifts what is drawn a little
    // towards the camera (see LidarDepth).
    let m = cam.matrix
    let depth = LidarDepth(
      height: LidarDepth.height(measured: shown?.lensZ, described: view.geometry?.lidar?.position[2]),
      toCamera: SIMD3(Double(m.columns.2.x), Double(m.columns.2.y), Double(m.columns.2.z)),
      overhead: LidarDepth.isOverhead(elevation: cam.elevation))
    let lift = depth.lift(LidarDepth.lineBias)
    let right = SIMD3(Double(m.columns.0.x), Double(m.columns.0.y), Double(m.columns.0.z))
    let up = SIMD3(Double(m.columns.1.x), Double(m.columns.1.y), Double(m.columns.1.z))
    materials[3].readsFromDepthBuffer = depth.testsPoints
    var frame = FrameDriver.Config()
    frame.configured = true
    frame.brushSamples = view.brushes?.samples
    frame.lensHeight = depth.height
    frame.lift = lift
    frame.camera = cam.matrix
    frame.follows = cam.follows && view.source != nil
    frame.sample = SIMD2(pose[0], pose[1])
    frame.trailWidth = max(0.017, scale * 2.7)
    frame.tailMaterial = materials[4]
    if view.showTrail, shown?.live == true, let end = view.history.trail.last {
      frame.tailStart = SIMD2(Double(end.x), Double(end.y))
    }
    frame.showBeam = live
    frame.beamMaterial = materials[2]
    frame.beamWidth = 2.2 * scale
    frame.lengths = lengths
    driver.configure(frame, source: view.source) { [weak self] in
      Task { @MainActor in self?.settle() }
    }
    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    // The camera's place is the frame driver's (it follows the presented
    // robot); only its scale is set here.
    lens.camera?.orthographicScale = cam.span / 2
    robotMap.update(view.robotMap, depth: depth, colour: view.mapColour, dark: view.mapBackdropDark)
    if brushes !== view.brushes {
      brushes?.root.removeFromParentNode()
      brushes = view.brushes
      if let brushes { scene?.rootNode.addChildNode(brushes.root) }
    }
    // Dark paint only over a dark floor: a mesh scene stays light in both appearances.
    brushes?.display(.init(dark: SceneBackdrop(theme: theme, mesh: sceneFile.meshView != nil).isDark, overhead: depth.overhead),
                     main: view.showMainBrush, side: view.showSideBrush)
    var lines = Array(repeating: Mesh(), count: layers.count)
    let last = view.history.last?.bin
    let points = view.history.beams
    let bins = max(1, shown?.head?.bins ?? 360)
    for (index, r) in points.enumerated() {
      let age = last.map { ($0 - r.bin + bins) % bins } ?? 90
      if view.showRays {
        if age <= 20 || r.bin % 4 == 0 {
          // The newest sample's ray is white, unless the live beam is.
          let level = age == 0 && !live ? 2 : age <= 20 ? 1 : 0
          let dx = r.x - r.ox
          let dy = r.y - r.oy
          let d = hypot(dx, dy)
          if d > 0.15 {
            lines[level].stroke(
              r.ox + 0.15 * dx / d + lift.x, r.oy + 0.15 * dy / d + lift.y, r.x + lift.x, r.y + lift.y,
              (level == 2 ? 2.2 : 1.05) * scale, depth.height + lift.z)
          }
        }
        if index > 0 && points[index - 1].distance > 0 && r.distance > 0 {
          let prev = points[index - 1]
          let z = depth.height + lift.z
          lines[5].quad(
            v(r.ox + lift.x, r.oy + lift.y, z), v(r.x + lift.x, r.y + lift.y, z),
            v(prev.x + lift.x, prev.y + lift.y, z), v(prev.ox + lift.x, prev.oy + lift.y, z))
        }
      }
      if view.showHits && r.distance > 0 {
        let radius = scale * (age < 16 ? 2.5 : 1.65)
        let corners = depth.marker(x: r.x, y: r.y, radius: radius, right: right, up: up)
        lines[3].quad(vec(corners[0]), vec(corners[1]), vec(corners[2]), vec(corners[3]))
      }
    }
    let ring = 0.205 + scale * 2
    for i in 0..<56 {
      let phi = Double(i) * Double.pi / 28
      let end = Double(i + 1) * Double.pi / 28
      lines[6].stroke(
        ring * cos(phi), ring * sin(phi), ring * cos(end), ring * sin(end), scale * 1.6, 0.035)
    }
    updateTrail(view.showTrail ? view.history.trail : [], scale: scale)
    // Layer 4 owns persistent trail chunks, independent of LiDAR redraws.
    for i in layers.indices where i != 4 {
      layers[i].geometry = lines[i].geometry(materials[i])
    }
    SCNTransaction.commit()
    // The frame driver places the robot, the camera, the tail and the beam in
    // the render delegate, once per drawn frame. This thread never does: while
    // rendering continuously the loop supplies the frames; otherwise the
    // request below makes one, and it uses the configuration handed over above.
    if onScreen, view.source?.moving(at: now, beam: live) == true { setContinuous(true) }
    if !continuous { needsDisplay = true }
  }
}

struct SceneViewport: NSViewRepresentable {
  let sceneFile: SceneFile
  let camera: SceneProjection
  let pose: [Double]
  let history: ScanHistory
  let emitted: UInt64  // Drives redraws even when the chassis is stationary.
  let showRays, showHits: Bool
  let showTrail: Bool
  /// A scene that is not on screen skips its frames.
  var active = true
  /// Where the robot, the follow camera and the scanner's beam come from at
  /// the display's rate. Without one the scene draws the sample it is given.
  var source: PoseSource?
  var softReader: PhysicsReader?
  /// The drawn figures of the robot. Its scanner height stands in for a run
  /// that has no measured one.
  var geometry: RobotGeometry?
  var robotMap: RobotMapLayer.Input?
  var brushes: BrushLayer?
  var showMainBrush = false, showSideBrush = false
  /// The robot's map over the scene: what is behind it, not the window's appearance.
  fileprivate var mapColour: Int { SceneBackdrop(theme: theme, mesh: sceneFile.meshView != nil).map }
  /// Whether the map's room tints go on dark paint.
  fileprivate var mapBackdropDark: Bool { SceneBackdrop(theme: theme, mesh: sceneFile.meshView != nil).isDark }
  @Environment(\.colorScheme) private var colorScheme

  private var theme: SceneTheme {
    colorScheme == .light ? .day : .night
  }
  func makeNSView(context: Context) -> SCNView { MapRenderer(sceneFile: sceneFile, theme: theme, geometry: geometry) }
  func updateNSView(_ nsView: SCNView, context: Context) {
    guard let renderer = nsView as? MapRenderer else { return }
    renderer.show(onScreen: active)
    guard active else { return }
    renderer.show(sceneFile)
    renderer.apply(theme: theme, in: self)
    renderer.drawFrame(self)
  }
}
