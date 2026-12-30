// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The flat display geometry of a scene's mesh: the file the scene's `view` member
/// names, else `<mesh>.view` beside the mesh. Triangles in map metres, nine coordinates each,
/// grouped by colour (decimal RGB). The app draws it; the engine never reads
/// it. Only the comparison reads the original mesh in the app.
struct MeshView: Decodable, Sendable {
  let grid: String
  let groups: [String: [Float]]
}

/// A scene file on the data volume, outside the application bundle: the
/// occupancy grid, its poses, and the mesh it may name (docs/scene-format.md).
/// The grid defines the scene frame. A mesh supplies the simulated surfaces,
/// the display geometry and the comparison's ideal scan.
struct SceneFile: Sendable {
  struct Room: Decodable, Identifiable, Sendable {
    let id: Int
    let name: String
    let x, y: Double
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
    let dockFile: String?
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
  /// Dock/charger position [x, y, yaw] in metres/radians; nil where the
  /// scene has no dock.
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
  /// The description of the station at `dock`; without one `dock` is only a
  /// marker.
  var stationFile: URL? = nil
  /// Rest geometry for the scene view, read by the engine from this file.
  var softPreview: NativeRuntime.SoftPreview? = nil
  /// The mesh's drawing, where `viewFile` names one instead of a display file.
  var drawing: RobotMesh.Half? = nil
  let comparison = ReferenceScanCache()

  /// The mesh is drawn, by its drawing or its display file.
  var hasDisplay: Bool { drawing != nil || meshView != nil }

  /// The grid's step edge, unless a mesh replaces the grid's floor: the
  /// engine then simulates the mesh's real floor and ignores the edge.
  var edge: [Double]? { mesh == nil ? drop : nil }

  /// Read a scene file and, when it names a mesh, the mesh's drawing or display file.
  /// Members the app does not use (`surface`, `origin`, …) are left to the
  /// engine.
  static func read(
    from url: URL, runtime: URL = Bundle.main.bundleURL.appendingPathComponent("Contents/Frameworks/libsweepersim_mac.dylib")
  ) throws -> Self {
    let file = try JSONDecoder().decode(File.self, from: Data(contentsOf: url))
    let (cells, overflowed) = file.width.multipliedReportingOverflow(by: file.height)
    guard file.width > 0, file.height > 0, !overflowed, cells == file.grid.utf8.count, file.cell > 0
    else { throw Invalid(errorDescription: L.errorGridSize(file: url.lastPathComponent)) }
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
    var drawing: RobotMesh.Half?
    var problem: String?
    var isDirectory: ObjCBool = false
    if let display = viewFile,
      FileManager.default.fileExists(atPath: display.path, isDirectory: &isDirectory) && isDirectory.boolValue
        || display.lastPathComponent == "scene.json" {
      do { drawing = try RobotMesh.drawing(display, library: runtime) } catch { problem = error.localizedDescription }
    } else if let display = viewFile {
      do {
        let decoded = try JSONDecoder().decode(MeshView.self, from: Data(contentsOf: display))
        if decoded.grid != file.grid {
          problem = L.errorViewGrid(file: display.lastPathComponent)
        } else if !decoded.groups.values.allSatisfy({ $0.count % 9 == 0 }) {
          problem = L.errorViewTriangle(file: display.lastPathComponent)
        } else {
          view = decoded
        }
      } catch {
        problem = L.errorViewUnreadable(file: display.lastPathComponent, detail: error.localizedDescription)
      }
    }
    return Self(
      source: url, name: file.name ?? url.deletingPathExtension().lastPathComponent,
      width: file.width, height: file.height, cell: file.cell, grid: file.grid,
      start: pose(file.start) ?? pose(file.dockApproach) ?? middle,
      drop: drop, wall: pose(file.wall), stairs: pose(file.stairs), segments: file.segments ?? [],
      dock: pose(file.dock), dockApproach: pose(file.dockApproach),
      mesh: mesh, viewFile: viewFile, meshView: view, meshViewProblem: problem,
      stationFile: pose(file.dock).flatMap { _ in file.dockFile.map(named) },
      softPreview: try file.soft.map { try NativeRuntime.SoftPreview(library: runtime, file: named($0)) },
      drawing: drawing)
  }
}
