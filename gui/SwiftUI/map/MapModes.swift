// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What of the scene and of the robot's own map the Simulation screen shows.
enum MapMode: String, CaseIterable, Identifiable {
  case scene = "scene_and_slam"
  case alone = "title"
  case registered
  case reference = "reference_slam"

  var id: String { rawValue }
  var title: String {
    switch self {
    case .scene: L.mapSceneAndSlam
    case .alone: L.mapTitle
    case .registered: L.mapRegistered
    case .reference: L.mapReferenceSlam
    }
  }
  /// The whole robot map lies over the scene, floor and all, whatever the layers say.
  var robotMapInFull: Bool { self == .registered || self == .reference }
}

extension SceneFile {
  /// The scene as the ideal scanner sees it: its walls and its floor, flat.
  func reference(_ scan: ReferenceScan) -> SceneFile {
    let cells = scan.cells.map { cell -> UInt8 in
      switch cell {
      case RobotMapGrid.wall: UInt8(ascii: "#")
      case RobotMapGrid.free: UInt8(ascii: ".")
      default: UInt8(ascii: "?")
      }
    }
    return SceneFile(
      source: source.appendingPathExtension("reference"), name: name, width: scan.width, height: scan.height,
      cell: scan.cell, grid: String(decoding: cells, as: UTF8.self), start: start, drop: nil, wall: nil,
      stairs: nil, segments: segments, dock: dock, dockApproach: dockApproach, mesh: nil, viewFile: nil,
      meshView: nil, meshViewProblem: nil)
  }
}
