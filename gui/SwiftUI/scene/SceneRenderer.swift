// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit
import SwiftUI
import simd

/// What is drawn before what in the scene. The floor's marks and the robot's
/// map come before the robot: from above they ignore the depth, and drawn
/// after it they would lie on it.
enum SceneOrder {
  static let mainBrush = 1, sideBrush = 2, trail = 3, roomTint = 4, map = 5
  /// Over everything from above, so before the robot.
  static let cloud = 6
  static let robot = 7
  static let fan = 8, rayOld = 9, rayNear = 10, rayNewest = 11, ring = 12, echo = 13
  /// The panes of a scene's drawing: seen through what lies under them.
  static let seeThrough = 14
}

/// What the lidar, the trail and the ring are drawn into: each with its place
/// in the drawing order and its material.
enum DrawLayer: CaseIterable {
  case rayOld, rayNear, rayNewest, echo, trail, fan, ring
  /// What a pane of glass turned: rays and echo points.
  case mirroredRay, mirroredEcho

  var order: Int {
    switch self {
    case .rayOld: SceneOrder.rayOld
    case .rayNear, .mirroredRay: SceneOrder.rayNear
    case .rayNewest: SceneOrder.rayNewest
    case .echo, .mirroredEcho: SceneOrder.echo
    case .trail: SceneOrder.trail
    case .fan: SceneOrder.fan
    case .ring: SceneOrder.ring
    }
  }

  /// The colours of the trail and of mirrored rays follow what is behind them.
  func material(_ t: SceneTheme, _ backdrop: SceneBackdrop) -> SCNMaterial {
    let m: SCNMaterial
    switch self {
    case .rayOld: m = surface(t.rayOld, t.rayOldAlpha)
    case .rayNear: m = surface(t.rayNear, t.rayNearAlpha)
    case .rayNewest: m = surface(t.rayNewest)
    case .echo: m = surface(t.hit)
    case .trail: m = surface(backdrop.trail)
    case .fan: m = surface(t.fan, t.fanAlpha)
    case .ring: m = surface(t.ring)
    case .mirroredRay, .mirroredEcho: m = surface(backdrop.mirrored)
    }
    // The ring is drawn over everything. Rays hide nothing. The echo points read the depth
    // buffer in the oblique view (drawFrame switches that off from above) and
    // write none.
    if [.rayOld, .rayNear, .echo, .mirroredRay, .mirroredEcho, .ring].contains(self) { m.writesToDepthBuffer = false }
    if self == .ring { m.readsFromDepthBuffer = false }
    return m
  }
}

/// World-space presentation only. The run's trail is already thinned by shape
/// (at most `SWEEPERSIM_TRAIL_POINTS` points), so it is drawn as it is:
/// resampling it by index would join points metres apart with straight
/// diagonals. A longer source (the bench's own history) keeps a full-resolution
/// recent part and samples the older part at a stable, chunk-aligned boundary.
/// At most `segmentLimit` segments in `segmentLimit / chunkSize` meshes; the
/// per-frame work is bounded by that, not by the length of the run.
enum TrailPresentation {
  static let chunkSize = 256
  static let segmentLimit = Int(SWEEPERSIM_TRAIL_POINTS)
  static let recentSegments = 2048
  static let olderSegments = segmentLimit - recentSegments - chunkSize

  /// The trail's width in the scene, for `scale` metres a point.
  static func width(scale: Double) -> Double { max(0.017, scale * 2.7) }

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
/// the joints of its model, the ring round it, the end of the trail, the follow camera and the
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
    /// What the robot's joints are posed from.
    var feed: RigFeed?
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
  private var pose: ScenePose?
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

  /// The robot's model has been read: it is posed from now on.
  func stand(_ new: ScenePose) {
    lock.lock()
    pose = new
    settling = false
    lock.unlock()
  }

  /// Whether the joints have something new to show, for a view that is idle.
  func turning(_ truth: BrushTruth?) -> Bool {
    lock.lock()
    let pose = pose, feed = config.feed
    lock.unlock()
    return pose?.turning(truth, feed: feed) ?? false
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
    let pose = pose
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
    ring.simdPosition = vec(x, y, 0)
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
      // The head turns in the robot's own plane, which tilts with it.
      let along = SIMD3<Double>(chassis.simdOrientation.act(Vec(Float(cos(head.bearing)), Float(sin(head.bearing)), 0)))
      let lens = SIMD3(head.x, head.y, shown?.lensZ ?? c.lensHeight) + c.lift
      if length > 0.15 { beamMesh.stroke(lens + along * 0.15, lens + along * length, c.beamWidth) }
    }
    beam.geometry = c.beamMaterial.flatMap { beamMesh.geometry($0) }
    let jointsMoving = pose?.draw(c.feed, truth: shown?.truth, live: shown?.live == true, at: now) ?? false
    SCNTransaction.commit()
    return source?.moving(at: now, beam: c.showBeam) == true || jointsMoving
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

@MainActor final class SceneRenderer: SCNView {
  private let lens = SCNNode(), chassis: SCNNode
  private let robotMap = RobotMapLayer()
  private let skins = SoftSkinLayer()
  private weak var brushes: BrushLayer?
  /// The robot's model, once read, and what a hand has changed of it.
  private var robotModel: MechanicsRig?
  private var changedParts = [String: Bool]()
  /// The view looks straight down: a station read meanwhile stays hidden.
  private var overhead = false
  private let layers = Dictionary(uniqueKeysWithValues: DrawLayer.allCases.map { layer in
    let node = SCNNode()
    node.renderingOrder = layer.order
    return (layer, node)
  })
  private var materials: [DrawLayer: SCNMaterial]
  private let cloud = CloudLayer()
  private var theme: SceneTheme
  private var sceneFile: SceneFile
  private var sceneNode = SCNNode()
  private var dockMarker: SCNNode?
  /// The station's model, and what it is made from: the meshes read, and the
  /// station's description they were read with.
  private var station: SceneStation?
  private var meshes: (robot: RobotMesh, station: URL?)?
  private let robot: (description: URL, library: URL)?
  private var stationShown: (@MainActor (Bool) -> Void)?

  private static func layerMaterials(_ t: SceneTheme, mesh: Bool) -> [DrawLayer: SCNMaterial] {
    let backdrop = SceneBackdrop(theme: t, mesh: mesh)
    return Dictionary(uniqueKeysWithValues: DrawLayer.allCases.map { ($0, $0.material(t, backdrop)) })
  }
  private struct TrailChunk {
    let node = SCNNode()
    var points = [CGPoint]()
  }
  private var trailChunks = [TrailChunk]()
  private var trailWidth: Double?
  private let tail = SCNNode(), beam = SCNNode()
  /// The pressed bumper's arc; it goes with the chassis.
  let bumper = SCNNode()
  /// The shell's radius and how far its centre is ahead of the pose.
  private let shell: (radius: Double, ahead: Double)
  private let driver: FrameDriver
  private var source: PoseSource?
  private var continuous = false
  private var beamShown = false
  private var onScreen = true
  private var watch: Timer?

  init(sceneFile: SceneFile, theme: SceneTheme, geometry: RobotGeometry?, robot: URL?,
       library: URL? = ViewRuntime.bundled, meshFault: (@MainActor (String?) -> Void)? = nil,
       stationShown: (@MainActor (Bool) -> Void)? = nil) {
    self.robot = robot.flatMap { description in library.map { (description, $0) } }
    self.stationShown = stationShown
    chassis = sceneRobot(geometry)
    shell = (geometry?.radius ?? 0.17, geometry.map { Double($0.shellCentre(x: 0, y: 0, yaw: 0).x) } ?? 0)
    self.sceneFile = sceneFile
    self.theme = theme
    materials = Self.layerMaterials(theme, mesh: sceneFile.hasDisplay)
    driver = FrameDriver(chassis: chassis, lens: lens, ring: layers[.ring]!, tail: tail, beam: beam)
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
    SceneRobot.lights(in: root)
    sceneNode = makeSceneNode(sceneFile, theme)
    root.addChildNode(sceneNode)
    skins.show(sceneFile.softPreview, in: root)
    standDockMarker()
    bumper.renderingOrder = SceneOrder.ring
    chassis.addChildNode(bumper)
    root.addChildNode(chassis)
    root.addChildNode(robotMap.root)
    if let robot, let library, let place = chassis.childNodes.first {
      let station = sceneFile.stationFile
      SceneRobot.show(robot, station: station, in: place, dark: theme.background == SceneTheme.night.background, library: library) { [weak self] model, mesh in
        self?.robotModel = model
        _ = model.fit(self?.changedParts ?? [:])
        self?.driver.stand(ScenePose(model.presentation))
        meshFault?(mesh.fault)
        self?.meshes = (mesh, station)
        self?.standStation()
        self?.needsDisplay = true
      }
    }
    root.addChildNode(cloud.root)
    for layer in DrawLayer.allCases { root.addChildNode(layers[layer]!) }
    // The end of the trail and the live beam are drawn by the frame driver.
    tail.renderingOrder = DrawLayer.trail.order
    layers[.trail]!.addChildNode(tail)
    beam.renderingOrder = DrawLayer.rayNewest.order
    layers[.rayNewest]!.addChildNode(beam)
    standStation()
  }
  required init?(coder: NSCoder) { fatalError("Use init(sceneFile:theme:geometry:)") }

  /// The dock's mark on the floor, if the scene places a dock.
  private func standDockMarker() {
    guard let dock = sceneFile.dock else { return }
    let marker = dockNode(dock)
    scene!.rootNode.addChildNode(marker)
    dockMarker = marker
  }

  /// The trail's pieces are built again from the next points.
  private func dropTrail() {
    for chunk in trailChunks { chunk.node.removeFromParentNode() }
    trailChunks = []
    trailWidth = nil
  }

  /// Puts the station's model where the scene has its station, in place of the
  /// one before. A station of another description is read first.
  private func standStation() {
    station?.root.removeFromParentNode()
    station = nil
    defer {
      if let stationShown {
        let drawn = station != nil
        Task { stationShown(drawn) }
      }
    }
    guard let meshes, let file = sceneFile.stationFile, let dock = sceneFile.dock else { return }
    if file != meshes.station {
      guard let robot else { return }
      // Asked for once: the meshes are marked as this station's before they are.
      self.meshes = (meshes.robot, file)
      Task { [weak self] in
        guard let mesh = await SceneRobot.read(robot.description, station: file, library: robot.library),
          self?.meshes?.station == file else { return }
        self?.meshes = (mesh, file)
        self?.standStation()
        self?.needsDisplay = true
      }
    }
    guard let half = meshes.robot.station else { return }
    let made = SceneRobot.station(half, fittedAtStart: meshes.robot.fittedAtStart, dock: dock)
    _ = made.body.fit(changedParts)
    made.root.isHidden = overhead
    scene!.rootNode.addChildNode(made.root)
    station = made
  }

  /// Another scene was chosen: its scene and dock replace the old ones; the
  /// trail starts again.
  func show(_ newSceneFile: SceneFile) {
    guard newSceneFile.source != sceneFile.source else { return }
    let meshChanged = sceneFile.hasDisplay != newSceneFile.hasDisplay
    sceneFile = newSceneFile
    // The other kind of scene has other floors behind the trail.
    if meshChanged { materials = Self.layerMaterials(theme, mesh: sceneFile.hasDisplay) }
    let root = scene!.rootNode
    skins.show(sceneFile.softPreview, in: root)
    sceneNode.removeFromParentNode()
    sceneNode = makeSceneNode(sceneFile, theme)
    root.insertChildNode(sceneNode, at: 0)
    dockMarker?.removeFromParentNode()
    dockMarker = nil
    standDockMarker()
    standStation()
    dropTrail()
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
    materials = Self.layerMaterials(new, mesh: sceneFile.hasDisplay)
    dropTrail()
  }

  private func updateTrail(_ source: [CGPoint], scale: Double) {
    let points = TrailPresentation.points(source)
    let size = TrailPresentation.chunkSize
    let segments = max(0, points.count - 1)
    let count = (segments + size - 1) / size
    let width = TrailPresentation.width(scale: scale)
    let widthChanged = trailWidth != width
    trailWidth = width

    // A reset or shorter replacement removes stale geometry immediately.
    // Every chunk comes solely from the current snapshot, never a cached tail.
    while trailChunks.count > count {
      trailChunks.removeLast().node.removeFromParentNode()
    }
    while trailChunks.count < count {
      let chunk = TrailChunk()
      chunk.node.renderingOrder = DrawLayer.trail.order
      layers[.trail]!.addChildNode(chunk.node)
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
      trailChunks[i].node.geometry = mesh.geometry(materials[.trail])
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
    if moving {
      driver.rearm()
      return
    }
    setContinuous(false)
  }

  private var moving: Bool {
    guard let source else { return false }
    return source.moving(beam: beamShown) || driver.turning(source.shown()?.truth)
  }

  /// A cheap look, 20 times a second, at whether the run began to move the
  /// robot, its joints or the beam while the view was idle.
  private func poll() {
    if onScreen, skins.refresh(), !continuous { needsDisplay = true }
    guard onScreen, !continuous, moving else { return }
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
        lengths[r.bin] = Float(simd_distance(r.straightEnd, r.origin))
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
    materials[.echo]!.readsFromDepthBuffer = depth.testsPoints
    materials[.mirroredEcho]!.readsFromDepthBuffer = depth.testsPoints
    var frame = FrameDriver.Config()
    frame.configured = true
    frame.brushSamples = view.brushes?.samples
    frame.feed = view.brushes?.feed
    frame.lensHeight = depth.height
    frame.lift = lift
    frame.camera = cam.matrix
    frame.follows = cam.follows && view.source != nil
    frame.sample = SIMD2(pose[0], pose[1])
    frame.trailWidth = TrailPresentation.width(scale: scale)
    frame.tailMaterial = materials[.trail]
    if view.showTrail, shown?.live == true, let end = view.history.trail.last {
      frame.tailStart = SIMD2(Double(end.x), Double(end.y))
    }
    frame.showBeam = live
    frame.beamMaterial = materials[.rayNewest]
    frame.beamWidth = 2.2 * scale
    frame.lengths = lengths
    driver.configure(frame, source: view.source) { [weak self] in
      Task { @MainActor in self?.settle() }
    }
    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    changedParts = view.changedParts
    _ = robotModel?.fit(changedParts)
    _ = station?.body.fit(changedParts)
    // From above the marker stands for the station; else its model does.
    overhead = depth.overhead
    station?.root.isHidden = overhead
    dockMarker?.isHidden = station != nil && !overhead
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
    let backdrop = SceneBackdrop(theme: theme, mesh: sceneFile.hasDisplay)
    cloud.update(view.cloud, depth: depth, backdrop: backdrop)
    brushes?.display(.init(dark: backdrop.isDark, overhead: depth.overhead),
                     main: view.showMainBrush, side: view.showSideBrush)
    var lines = Dictionary(uniqueKeysWithValues: DrawLayer.allCases.map { ($0, Mesh()) })
    let last = view.history.last?.bin
    let points = view.history.beams
    let bins = max(1, shown?.head?.bins ?? 360)
    for (index, r) in points.enumerated() {
      let age = last.map { ($0 - r.bin + bins) % bins } ?? 90
      if view.showRays {
        // Glass mirrors only a few of a turn's rays: they are all drawn, and do not fade.
        if age <= 20 || r.bin % 4 == 0 || !r.mirrored.isEmpty {
          // The newest sample's ray is white, unless the live beam is.
          let level: DrawLayer = age == 0 && !live ? .rayNewest : age <= 20 ? .rayNear : .rayOld
          let from = r.origin, end = r.straightEnd
          let d = simd_distance(from, end)
          if d > 0.15 {
            // Thinner where nothing came back.
            let width = (r.distance > 0 ? (level == .rayNewest ? 2.2 : 1.05) : 0.4) * scale
            lines[level]!.stroke(from + (end - from) * (0.15 / d) + lift, end + lift, width)
          }
          for (from, to) in zip(r.mirrored, r.mirrored.dropFirst()) {
            lines[.mirroredRay]!.stroke(from + lift, to + lift, 1.4 * scale)
          }
        }
        if index > 0 && points[index - 1].distance > 0 && r.distance > 0 {
          let prev = points[index - 1]
          lines[.fan]!.quad(
            vec(r.origin + lift), vec(r.straightEnd + lift), vec(prev.straightEnd + lift), vec(prev.origin + lift))
        }
      }
      if view.showHits && r.distance > 0 {
        let radius = scale * (age < 16 ? 2.5 : 1.65)
        let corners = depth.marker(at: r.end, radius: radius, right: right, up: up)
        lines[r.mirrored.isEmpty ? .echo : .mirroredEcho]!
          .quad(vec(corners[0]), vec(corners[1]), vec(corners[2]), vec(corners[3]))
      }
    }
    let ring = 0.205 + scale * 2
    for i in 0..<56 {
      let phi = Double(i) * Double.pi / 28
      let end = Double(i + 1) * Double.pi / 28
      lines[.ring]!.stroke(
        ring * cos(phi), ring * sin(phi), ring * cos(end), ring * sin(end), scale * 1.6, 0.035)
    }
    var arc = Mesh()
    if view.bumped {
      // Just outside the shell, so that it does not hide the arc.
      let radius = shell.radius + 0.0055
      for i in 0..<24 {
        let a = Double(i) * .pi / 24 - .pi / 2, b = a + .pi / 24
        arc.stroke(
          shell.ahead + radius * cos(a), radius * sin(a), shell.ahead + radius * cos(b), radius * sin(b),
          4 * scale, 0.07)
      }
    }
    let red = surface(theme.lip)
    red.readsFromDepthBuffer = false
    bumper.geometry = arc.geometry(red)
    updateTrail(view.showTrail ? view.history.trail : [], scale: scale)
    // The trail's layer owns persistent chunks, independent of LiDAR redraws.
    for layer in DrawLayer.allCases where layer != .trail {
      layers[layer]!.geometry = lines[layer]!.geometry(materials[layer])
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
