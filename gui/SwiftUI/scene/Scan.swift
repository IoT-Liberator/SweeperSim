// SPDX-License-Identifier: Apache-2.0
import AppKit
import Foundation
import UniformTypeIdentifiers

/// The display geometry of a scene's mesh: the file the scene's `view` member
/// names, else `<mesh>.view` beside the mesh. Triangles in map metres, nine coordinates each,
/// grouped by colour (decimal RGB). The app draws it; the engine never reads
/// it. Only the comparison reads the original mesh in the app.
struct MeshView: Decodable, Sendable {
  let grid: String
  let groups: [String: [Float]]
}

/// A scene file on the data volume, outside the application bundle: the
/// occupancy grid, its poses, and the mesh it may name (docs/surface.md).
/// The grid defines the scene frame. A mesh supplies the simulated surfaces,
/// the display geometry and the comparison's ideal scan.
struct FloorPlan: Sendable {
  struct Room: Decodable, Identifiable, Sendable {
    let id: Int
    let name: String
    let x, y: Double
    var title: String {
      [
        16: "Bedroom", 17: "Office", 18: "Entrance", 19: "Living room", 20: "Kitchen", 21: "Bathroom",
        22: "Sauna", 24: "Garage", 25: "Stairs",
      ][id] ?? name
    }
  }
  /// The members as a scene file has them. Only the grid is required.
  private struct File: Decodable {
    let name: String?
    let width, height: Int
    let cell: Double
    let grid: String
    let start: [Double]?
    let drop, wall, stairs: [Double]?
    let segments: [Room]?
    let dock, dockApproach: [Double]?
    let mesh: String?
    let view: String?
    let soft: String?
  }
  private struct Invalid: LocalizedError {
    let errorDescription: String?
  }

  /// The scene file, and its `name` member or else its file name.
  let source: URL
  let name: String
  let width, height: Int
  let cell: Double
  let grid: String
  /// Where the bench places the robot unless told otherwise: the file's
  /// `start`, else its dock approach, else the middle of the grid.
  let start: [Double]
  /// The grid's step edge from A to B, and the bench's probe poses.
  let drop, wall, stairs: [Double]?
  let segments: [Room]
  /// Dock/charger position [x, y, yaw] in metres/radians, from charger_location entity.
  /// nil when the scene was extracted before dock support was added.
  let dock: [Double]?
  /// Free-space approach waypoint [x, y, yaw] 0.35 m in front of dock, facing into the room.
  let dockApproach: [Double]?
  /// The mesh the scene names, resolved against the scene file's directory.
  let mesh: URL?
  /// The mesh's display file: the scene's `view` member, resolved likewise,
  /// else `<mesh>.view`; none without a mesh.
  let viewFile: URL?
  /// Its geometry, when it exists and was made for this grid; otherwise why
  /// it is not drawn (the grid is drawn instead).
  let meshView: MeshView?
  let meshViewProblem: String?
  /// Rest geometry for the scene view, read by the engine from this file.
  var softPreview: NativeRuntime.SoftPreview? = nil
  let comparison = ComparisonScan()

  /// The grid's step edge, unless a mesh replaces the grid's floor: the
  /// engine then simulates the mesh's real floor and ignores the edge.
  var edge: [Double]? { mesh == nil ? drop : nil }

  /// Read a scene file and, when it names a mesh, the mesh's display file.
  /// Members the app does not use (`surface`, `origin`, …) are left to the
  /// engine.
  static func read(
    from url: URL, runtime: URL = Bundle.main.bundleURL.appendingPathComponent("Contents/Frameworks/libsweepersim_engine.dylib")
  ) throws -> Self {
    let file = try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    guard file.width > 0, file.height > 0, file.width * file.height == file.grid.utf8.count, file.cell > 0
    else { throw Invalid(errorDescription: "\(url.lastPathComponent): the grid does not match its size.") }
    let pose = { (p: [Double]?) in p.flatMap { $0.count == 3 && $0.allSatisfy(\.isFinite) ? $0 : nil } }
    let middle = [Double(file.width) * file.cell / 2, Double(file.height) * file.cell / 2, 0]
    let drop = file.drop.flatMap { e in
      e.count == 2 ? e + e : (e.count == 4 && e.allSatisfy(\.isFinite) ? e : nil)
    }
    let named = { (path: String) in
      URL(fileURLWithPath: path, relativeTo: url.deletingLastPathComponent()).standardizedFileURL
    }
    let mesh = file.mesh.map(named)
    let viewFile = mesh.map { mesh in file.view.map(named) ?? URL(fileURLWithPath: mesh.path + ".view") }
    var view: MeshView?
    var problem: String?
    if let display = viewFile {
      do {
        let decoded = try JSONDecoder().decode(MeshView.self, from: Data(contentsOf: display))
        if decoded.grid != file.grid {
          problem = "\(display.lastPathComponent) was made for another grid; the grid is drawn instead."
        } else if !decoded.groups.values.allSatisfy({ $0.count % 9 == 0 }) {
          problem = "\(display.lastPathComponent) has an incomplete triangle; the grid is drawn instead."
        } else {
          view = decoded
        }
      } catch {
        problem = "\(display.lastPathComponent) cannot be read (\(error.localizedDescription)); the grid is drawn instead."
      }
    }
    return Self(
      source: url, name: file.name ?? url.deletingPathExtension().lastPathComponent,
      width: file.width, height: file.height, cell: file.cell, grid: file.grid,
      start: pose(file.start) ?? pose(file.dockApproach) ?? middle,
      drop: drop, wall: pose(file.wall), stairs: pose(file.stairs), segments: file.segments ?? [],
      dock: pose(file.dock), dockApproach: pose(file.dockApproach),
      mesh: mesh, viewFile: viewFile, meshView: view, meshViewProblem: problem,
      softPreview: try file.soft.map { try NativeRuntime.SoftPreview(library: runtime, file: named($0)) })
  }

  func room(at p: [Double]) -> Room? {
    let x = Int(floor(p[0] / cell))
    let y = Int(floor(p[1] / cell))
    guard x >= 0, x < width, y >= 0, y < height else { return nil }
    let bytes = grid.utf8
    let id = Int(bytes[bytes.index(bytes.startIndex, offsetBy: y * width + x)]) - 65 + 16
    return segments.first { $0.id == id }
  }
  /// The app's own check of a start point against the grid. A scene with a
  /// mesh has no app-side check: the engine checks the body against the mesh
  /// and gives its reason when it refuses.
  func fits(at p: CGPoint) -> Bool {
    let r = 0.1765
    let bytes = grid.utf8
    for j in Int(floor((p.y - r) / cell))...Int(floor((p.y + r) / cell)) {
      for i in Int(floor((p.x - r) / cell))...Int(floor((p.x + r) / cell)) {
        guard i >= 0, j >= 0, i < width, j < height else { return false }
        let tile = bytes[bytes.index(bytes.startIndex, offsetBy: j * width + i)]
        if tile != 35 && tile != 63 { continue }
        let dx = max(0, abs(p.x - (Double(i) + 0.5) * cell) - cell / 2)
        let dy = max(0, abs(p.y - (Double(j) + 0.5) * cell) - cell / 2)
        if hypot(dx, dy) < r { return false }
      }
    }
    return true
  }
}

/// The scenes the app offers and the one in use. Configured into the bundle
/// at build time: `V6SceneReference` (the default) and the optional
/// `SceneReferences` list. Added at run time with Open Scene…, remembered
/// between launches in the app's defaults, as is the choice. A copy of the
/// app run outside a bundle (the command-line checks) takes `SWEEPERSIM_V6_SCENE`
/// as its default scene.
@MainActor final class SceneLibrary: ObservableObject {
  struct Entry: Identifiable, Hashable {
    let url: URL
    /// Configured into the bundle, or opened by the user.
    let configured: Bool
    /// The scene's `name` member, else its file name.
    let title: String
    var id: String { url.path }

    init(url: URL, configured: Bool) {
      self.url = url
      self.configured = configured
      let members = (try? Data(contentsOf: url)).flatMap { try? JSONSerialization.jsonObject(with: $0) }
      let name = (members as? [String: Any])?["name"] as? String
      title = name.flatMap { $0.isEmpty ? nil : $0 } ?? url.deletingPathExtension().lastPathComponent
    }
  }

  static let shared = SceneLibrary()
  static let currentKey = "SceneCurrent"
  static let openedKey = "SceneOpened"
  /// Opened scenes kept in the list, newest first.
  static let openedLimit = 12

  @Published private(set) var entries = [Entry]()
  @Published private(set) var current: URL?
  private let configured: [URL]
  private let defaults: UserDefaults

  init(
    bundle: Bundle = .main, defaults: UserDefaults = .standard,
    environment: [String: String] = ProcessInfo.processInfo.environment
  ) {
    self.defaults = defaults
    var list = [URL]()
    func add(_ path: String?) {
      guard let path, !path.isEmpty else { return }
      let url = URL(fileURLWithPath: path).standardizedFileURL
      if !list.contains(url) { list.append(url) }
    }
    if let path = bundle.object(forInfoDictionaryKey: "V6SceneReference") as? String, !path.isEmpty {
      add(path)
    } else {
      add(environment["SWEEPERSIM_V6_SCENE"])
      add(bundle.url(forResource: "house", withExtension: "json", subdirectory: "scenes/default")?.path)
    }
    for path in bundle.object(forInfoDictionaryKey: "SceneReferences") as? [String] ?? [] { add(path) }
    configured = list
    rebuild()
    let remembered = defaults.string(forKey: Self.currentKey).map { URL(fileURLWithPath: $0) }
    if let remembered, entries.contains(where: { $0.url == remembered }),
      FileManager.default.fileExists(atPath: remembered.path)
    {
      current = remembered
    } else {
      current = configured.first
    }
  }

  private var opened: [URL] {
    (defaults.stringArray(forKey: Self.openedKey) ?? []).map { URL(fileURLWithPath: $0) }
  }

  private func rebuild() {
    entries =
      configured.map { Entry(url: $0, configured: true) }
      + opened.filter { !configured.contains($0) && FileManager.default.fileExists(atPath: $0.path) }
      .map { Entry(url: $0, configured: false) }
  }

  func select(_ url: URL) {
    guard url != current else { return }
    current = url
    defaults.set(url.path, forKey: Self.currentKey)
  }

  /// Add a scene file to the list (remembered) and use it.
  func open(_ file: URL) {
    let url = file.standardizedFileURL
    if !configured.contains(url) {
      let paths = [url.path] + opened.map(\.path).filter { $0 != url.path }
      defaults.set(Array(paths.prefix(Self.openedLimit)), forKey: Self.openedKey)
      rebuild()
    }
    select(url)
  }

  /// Take an opened scene off the list; the one in use falls back to the
  /// default. Configured scenes stay.
  func remove(_ url: URL) {
    guard !configured.contains(url) else { return }
    defaults.set(opened.map(\.path).filter { $0 != url.path }, forKey: Self.openedKey)
    rebuild()
    if current == url, let first = configured.first ?? entries.first?.url { select(first) }
  }

  /// Open Scene…: a file panel for a scene JSON.
  func chooseFile() {
    let panel = NSOpenPanel()
    panel.title = String(localized: "Open Scene")
    panel.message = String(localized: "Choose a scene file (JSON). A mesh it names is loaded with it.")
    panel.prompt = String(localized: "Open")
    panel.allowedContentTypes = [.json]
    panel.canChooseDirectories = false
    panel.allowsMultipleSelection = false
    panel.directoryURL = current?.deletingLastPathComponent()
    if panel.runModal() == .OK, let url = panel.url { open(url) }
  }
}

struct Beam: Decodable, Sendable {
  let tick: UInt64
  let bin: Int
  let ox, oy, x, y, distance: Double
  init(from decoder: Decoder) throws {
    var a = try decoder.unkeyedContainer()
    tick = try a.decode(UInt64.self)
    bin = try a.decode(Int.self)
    ox = try a.decode(Double.self)
    oy = try a.decode(Double.self)
    x = try a.decode(Double.self)
    y = try a.decode(Double.self)
    distance = try a.decode(Double.self)
  }

  init(_ ray: LiveRay) {
    tick = ray.tick; bin = Int(ray.bin)
    ox = ray.ox; oy = ray.oy; x = ray.x; y = ray.y; distance = ray.distance
  }
}
struct ScanState: Decodable, Sendable {
  let total: UInt64
  let hz, bins: Int
  let range: Double
  let pose: [Double]
  let rays: [Beam]
  let preview: [Beam]?
}

/// Typed bench binding. The display caches one sweep and the points the
/// shared reader publishes. Tick selection, preview handling, echo statistics,
/// drive pairs and CSV conventions are owned by the Rust projection.
final class ScanHistory {
  private struct Summary {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var count: UInt32 = 0, hits: UInt32 = 0, last: UInt32 = 0, flags: UInt32 = 0
    var minimum = 0.0, maximum = 0.0
    var beams: UnsafePointer<LiveRay>?
  }
  private struct Drive {
    var abi: UInt32 = 1, size = UInt32(MemoryLayout<Self>.stride)
    var tick: UInt64 = 0, duty = 0.0, speed = 0.0
  }
  private let api: TraceLibrary?
  private let bench: OpaquePointer?
  init(api: TraceLibrary? = TraceLibrary.bundled) {
    self.api = api
    bench = api?.benchCreate()
  }
  deinit { if let bench { api?.benchFree(bench) } }
  private(set) var beams = [Beam]()
  private(set) var trail = [CGPoint]()
  private(set) var last: Beam?
  private(set) var hits = 0
  private(set) var minimum: Double?
  private(set) var maximum: Double?

  func setTrail(_ points: [CGPoint]) { trail = points }
  func setBeams(_ measurements: [Beam]) { update(2, measurements, 0, 0) }
  func append(_ state: ScanState) {
    let x = state.pose[0], y = state.pose[1]
    if let preview = state.preview { update(1, preview, x, y) }
    if state.preview == nil || !state.rays.isEmpty { update(0, state.rays, x, y) }
  }
  private func update(_ mode: UInt32, _ measurements: [Beam], _ x: Double, _ y: Double) {
    guard let api, let bench else { return }
    let input = measurements.compactMap { ray -> LiveRay? in
      guard let bin = UInt32(exactly: ray.bin) else { return nil }
      return LiveRay(tick: ray.tick, bin: bin, reserved: 0, ox: ray.ox, oy: ray.oy,
                     x: ray.x, y: ray.y, distance: ray.distance)
    }
    var data = Summary()
    let status = input.withUnsafeBytes {
      api.benchScan(bench, mode, x, y, $0.baseAddress, UInt32(input.count), &data)
    }
    guard status == 0, data.abi == 1 else { return }
    beams = UnsafeBufferPointer(start: data.beams, count: Int(data.count)).map(Beam.init)
    hits = Int(data.hits)
    minimum = hits == 0 ? nil : data.minimum
    maximum = hits == 0 ? nil : data.maximum
    last = data.flags & 8 == 0 ? nil : beams[Int(data.last)]
    if data.flags & 1 != 0 { trail.removeAll(keepingCapacity: true) }
    if data.flags & 2 != 0 { trail.append(CGPoint(x: x, y: y)) }
  }
  func drive(_ state: Snapshot) -> (tick: UInt64, duty: Double, speed: Double)? {
    guard let api, let bench else { return nil }
    var sample = Drive()
    let m = state.motion
    let present: UInt32 = (m != nil ? 1 : 0) | (state.sensors != nil ? 2 : 0) | (state.lidar != nil ? 4 : 0)
    guard api.benchDrive(bench, state.ticks, present, m?.duty[0] ?? 0, m?.duty[1] ?? 0,
                         m?.wheels[0] ?? 0, m?.wheels[1] ?? 0, &sample) == 1, sample.abi == 1
    else { return nil }
    return (sample.tick, sample.duty, sample.speed)
  }
  func csv() throws -> String {
    guard let api, let bench else { throw CocoaError(.executableLink) }
    return try api.raysCSV(bench)
  }
}
