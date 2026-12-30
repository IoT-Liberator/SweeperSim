// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
import Foundation
import simd

extension SessionChecks {
  /// What the Simulation screen draws beside the scene itself: the zoom's
  /// range, the labels, the scale bar, the bumper's mark, the map modes and
  /// the scanner's scope.
  @MainActor static func checkSceneMarks() {
    let lens = SceneCamera()
    // Isometric, whole scene, and the same range as the other apps.
    precondition(!lens.overhead && lens.zoom == 1 && SceneCamera.zoomRange == 0.25...24)
    for _ in 0..<60 { lens.zoom(by: 1.3) }
    precondition(lens.zoom == 24, "\(lens.zoom)")
    for _ in 0..<60 { lens.zoom(by: 1 / 1.3) }
    precondition(lens.zoom == 0.25, "\(lens.zoom)")

    // The longest step that stays under 0.18 of the width.
    precondition(ScaleBar.metres(pointsPerMetre: 100, width: 1000) == 1)
    precondition(ScaleBar.metres(pointsPerMetre: 100, width: 1200) == 2)
    precondition(ScaleBar.metres(pointsPerMetre: 2000, width: 1000) == 0.05)
    precondition(ScaleBar.title(0.5) == "0.5 m" && ScaleBar.title(2) == "2 m")

    // Earlier labels win; one that would cover another or be cut is left out.
    func label(_ x: Double, _ y: Double) -> CGRect { SceneLabels.box(CGPoint(x: x, y: y), CGSize(width: 40, height: 20)) }
    let shown = SceneLabels.kept(
      [label(100, 100), label(120, 105), label(150, 100), label(10, 100), label(100, 195)],
      in: CGSize(width: 300, height: 200))
    precondition(shown == [true, false, true, false, false], "\(shown)")

    // The mark of a bump holds the time of the sample while it is pressed.
    var row = sweepersim_live_v1()
    row.ns = 3_000_000_000
    precondition(BumpMark.seconds(row) == nil && BumpMark.seconds(nil) == nil)
    row.bumper = 2
    precondition(BumpMark.seconds(row) == 3)

    precondition(MapMode.allCases.map(\.rawValue) == SharedData.mapModes, "\(SharedData.mapModes)")
    precondition(MapMode.allCases.map(\.robotMapInFull) == [false, false, true, true])

    // A reference scan as a scene: its walls, its floor and nothing else.
    let scan = ReferenceScan(width: 3, height: 2, cell: 0.05, scannerHeight: 0.1, cells: [0, 1, 2, 2, 1, 0])
    let house = madeUpScene()
    let reference = house.reference(scan)
    precondition(reference.grid == "?#..#?" && reference.width == 3 && reference.height == 2)
    precondition(reference.source != house.source && reference.mesh == nil)

    // The scope: the robot faces up; 1 m ahead and 1 m to its left at a 4 m
    // range in a circle of 100 points. A ray beyond the range stops at the rim
    // without an echo; old ones and those without an echo are not drawn.
    let now: UInt64 = 100_000_000
    func beam(_ x: Double, _ y: Double, _ distance: Double, _ tick: UInt64) -> Beam {
      Beam(tick: tick, bin: 0, ox: 1, oy: 1, x: x, y: y, distance: distance)
    }
    let rays = LidarScope.rays(
      [beam(2, 1, 1, now), beam(1, 2, 1, now), beam(9, 1, 8, now), beam(2, 1, 1, now - 36_000_001),
       beam(2, 1, 0, now)],
      now: now, yaw: 0, range: 4, radius: 100)
    precondition(rays.count == 3, "\(rays)")
    func near(_ a: CGPoint, _ x: Double, _ y: Double) -> Bool { hypot(a.x - x, a.y - y) < 1e-9 }
    precondition(near(rays[0].end, 0, -25) && near(rays[1].end, -25, 0) && near(rays[2].end, 0, -100))
    precondition(rays.map(\.echo) == [true, true, false])
    precondition(SharedData.scopeRanges == [1, 2, 4, 8] && SharedData.scopeRange == 4)
    print("SCENE_MARKS_OK zoom, scale bar, labels, bump, map modes, reference scene, scope")
  }
}
