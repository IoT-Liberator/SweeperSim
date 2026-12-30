// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import simd

extension SessionChecks {
  private static func point(_ x: Double, _ y: Double, _ z: Double, mirrored: Bool = false) -> sweepersim_cloud_point_v1 {
    .init(x: Float(x), y: Float(y), z: Float(z), kind: mirrored ? SWEEPERSIM_CLOUD_MIRRORED : 0)
  }

  /// A square of points 10 cm wide, 5 mm apart, on the floor.
  private static func patch(_ x: Double, _ y: Double, mirrored: Bool = false) -> [sweepersim_cloud_point_v1] {
    (0..<400).map { point(x + Double($0 % 20) * 0.005, y + Double($0 / 20) * 0.005, 0.02, mirrored: mirrored) }
  }

  /// The point cloud: held in chunks, kept until a run or a scene begins anew,
  /// drawn a geometry a chunk of which only the last is made again, seen on
  /// the floor and hidden by a wall.
  @MainActor static func checkPointCloud() throws {
    let size = PointCloud.chunkSize
    let many = (0..<size + 10).map { point(Double($0), 0, 0, mirrored: $0 == size + 1) }
    var cloud = PointCloud()
    cloud.append(Array(many[..<100]))
    cloud.append(Array(many[100...]))
    precondition(cloud.chunks.map(\.count) == [size, 10] && cloud.count == size + 10)
    precondition(cloud.chunks[1][1].kind == SWEEPERSIM_CLOUD_MIRRORED && cloud.chunks[1][0].x == Float(size))

    // The window: batches add up, a cloud that began anew replaces, a new run clears.
    let run = RobotRun()
    var update = RunUpdate()
    update.cloud = [Array(many[..<50]), Array(many[50..<80])]
    run.apply(update)
    precondition(run.cloud.count == 80)
    var anew = RunUpdate()
    anew.cloudBegan = true
    anew.cloud = [Array(many[..<5])]
    run.apply(anew)
    precondition(run.cloud.count == 5 && run.cloud.generation == 1)
    run.clear()
    precondition(run.cloud.count == 0 && run.cloud.generation == 2)

    let layer = CloudLayer()
    let top = LidarDepth(height: 0.09, toCamera: SIMD3(0, 0, 1), overhead: true)
    let backdrop = SceneBackdrop(theme: .day, mesh: false)
    var held = PointCloud()
    held.append(many)
    layer.update(held.drawn, depth: top, backdrop: backdrop)
    let nodes = layer.root.childNodes
    precondition(nodes.count == 2 && !layer.root.isHidden)
    let full = nodes[0].geometry!, last = nodes[1].geometry!
    precondition(full.elements.count == 1 && full.elements[0].primitiveCount == size)
    precondition(last.elements.map(\.primitiveCount) == [9, 1])
    func colour(_ material: SCNMaterial) -> NSColor { material.diffuse.contents as! NSColor }
    precondition(colour(last.materials[0]) == paint(backdrop.cloud))
    precondition(colour(last.materials[1]) == paint(backdrop.mirrored))
    // From above over everything, as the echo points; obliquely hidden behind.
    precondition(!full.materials[0].readsFromDepthBuffer)
    held.append([point(1, 1, 0)])
    layer.update(held.drawn, depth: LidarDepth(height: 0.09, toCamera: SIMD3(0, -0.8, 0.6), overhead: false), backdrop: backdrop)
    precondition(layer.root.childNodes[0].geometry === full && full.materials[0].readsFromDepthBuffer)
    precondition(layer.root.childNodes[1].geometry !== last)
    let grown = layer.root.childNodes[1].geometry!
    // Hidden, it keeps what it built.
    layer.update(nil, depth: top, backdrop: backdrop)
    layer.update(held.drawn, depth: top, backdrop: backdrop)
    precondition(layer.root.childNodes[1].geometry === grown && layer.root.childNodes[0].geometry === full)
    held.clear()
    held.append(Array(many[..<3]))
    layer.update(held.drawn, depth: top, backdrop: backdrop)
    precondition(layer.root.childNodes.count == 1 && layer.root.childNodes[0].geometry!.elements[0].primitiveCount == 3)

    checkCloudRows(many)
    try checkCloudFrames()
    print("POINT_CLOUD_OK chunks of \(size), kept and cleared as told, seen on the floor, hidden by a wall")
  }

  /// The layer asks for the rows of a chunk that changed, and of no other.
  @MainActor private static func checkCloudRows(_ made: [sweepersim_cloud_point_v1]) {
    let size = PointCloud.chunkSize
    var asked = [Int]()
    let layer = CloudLayer(), backdrop = SceneBackdrop(theme: .day, mesh: false)
    let top = LidarDepth(height: 0.09, toCamera: SIMD3(0, 0, 1), overhead: true)
    func show(_ count: Int, generation: Int = 0) -> [Int] {
      asked = []
      let rows = CloudRows(generation: generation, count: count) { from in
        asked.append(from)
        return made[from..<min(count, from + size)]
      }
      layer.update(rows, depth: top, backdrop: backdrop)
      return asked
    }
    precondition(show(size + 3) == [0, size] && show(size + 3) == [])
    precondition(show(size + 10) == [size] && layer.root.childNodes[1].geometry!.elements.count == 2)
    precondition(show(3, generation: 1) == [0] && layer.root.childNodes.count == 1)
  }

  /// Whole frames: a patch of points shows in its colour from above and
  /// obliquely, one behind a wall does not show obliquely.
  @MainActor private static func checkCloudFrames() throws {
    // A wall from x = 1.2 to 1.25, across the room.
    let row = String(repeating: ".", count: 24) + "#" + String(repeating: ".", count: 15)
    let scene = madeUpScene(String(repeating: row, count: 40))
    var cloud = PointCloud()
    // Seen from the south-east (quarter 0), what is just west of the wall is behind it.
    cloud.append(patch(0.6, 0.9) + patch(0.8, 1.2, mirrored: true) + patch(1.09, 0.5))
    let renderer = SceneRenderer(sceneFile: scene, theme: .day, geometry: nil, robot: nil)
    renderer.frame = NSRect(x: 0, y: 0, width: 800, height: 600)
    defer { renderer.show(onScreen: false) }
    let backdrop = SceneBackdrop(theme: .day, mesh: false)
    for overhead in [true, false] {
      let camera = SceneProjection(
        sceneFile: scene, size: CGSize(width: 800, height: 600), pose: [1.8, 1.8, 0], quarter: 0, overhead: overhead,
        zoom: 1, pan: .zero, follow: false)
      var view = SceneViewport(
        sceneFile: scene, camera: camera, pose: [1.8, 1.8, 0], history: ScanHistory(api: nil), emitted: 0,
        showRays: false, showHits: false, showTrail: false, changedParts: [:])
      func seen(_ colour: Int, _ x: Double, _ y: Double) -> Bool {
        renderer.drawFrame(view)
        let image = NSBitmapImageRep(data: renderer.snapshot().tiffRepresentation!)!
        let at = camera.project(x + 0.05, y + 0.05, 0.02)
        let scale = Double(image.pixelsWide) / 800
        let want = paint(colour)
        return (-6...6).contains { dx in
          (-6...6).contains { dy in
            // The snapshot's numbers are the frame's sRGB ones.
            let c = image.colorAt(x: Int(at.x * scale) + dx, y: Int(at.y * scale) + dy)!
            return abs(c.redComponent - want.redComponent) + abs(c.greenComponent - want.greenComponent)
              + abs(c.blueComponent - want.blueComponent) < 0.15
          }
        }
      }
      precondition(!seen(backdrop.cloud, 0.6, 0.9), "a cloud is drawn while it is not shown")
      view.cloud = cloud.drawn
      precondition(seen(backdrop.cloud, 0.6, 0.9), "no point on the floor, overhead \(overhead)")
      precondition(seen(backdrop.mirrored, 0.8, 1.2), "no mirrored point, overhead \(overhead)")
      precondition(seen(backdrop.cloud, 1.09, 0.5) == overhead, "the wall, overhead \(overhead)")
    }
  }
}
