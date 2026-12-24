// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
import Foundation

extension SessionChecks {
  @MainActor static func checkSceneCamera() {
    let sceneFile = SceneFile(
      source: URL(fileURLWithPath: "synthetic"), name: "Synthetic", width: 315, height: 227, cell: 0.05,
      grid: String(repeating: ".", count: 315 * 227), start: [2.5, 7.4, 0],
      drop: nil, wall: nil, stairs: nil, segments: [], dock: nil, dockApproach: nil,
      mesh: nil, viewFile: nil, meshView: nil, meshViewProblem: nil)
    let sample = SIMD2(sceneFile.start[0], sceneFile.start[1])
    let shown = PoseSource.Shown(
      x: 2.85, y: 7.3, yaw: 0.1, z: 0, roll: 0, pitch: 0, lensZ: nil, live: true, head: nil)
    let at = SIMD2(shown.x, shown.y)
    let moved = SIMD2(3.75, 7.25)
    for (overhead, quarter) in [(true, 0), (false, 0), (false, 1), (false, 2), (false, 3)] {
      let lens = SceneCamera()
      lens.overhead = overhead
      lens.showWholeScene()
      lens.pan = CGSize(width: 50, height: -30)
      lens.setFollow(true, at: nil)
      precondition(!lens.follow && lens.fixedCentre == nil)
      lens.setFollow(true, at: at)
      precondition(lens.follow && lens.pan == .zero)
      lens.zoom *= 1.3
      lens.quarter = quarter
      precondition(lens.follow && lens.fixedCentre == nil)
      lens.setFollow(false, at: at)
      precondition(!lens.follow && lens.fixedCentre == at && lens.zoom == 1.3)

      for size in [CGSize(width: 780, height: 810), CGSize(width: 1800, height: 540)] {
        func camera(_ pose: SIMD2<Double>) -> SceneProjection {
          SceneProjection(
            sceneFile: sceneFile, size: size, pose: [pose.x, pose.y, 0], quarter: lens.quarter, overhead: lens.overhead,
            zoom: lens.zoom, pan: lens.pan, follow: lens.follow, fixedCentre: lens.fixedCentre)
        }
        for zoom in [0.65, 1, 6] {
          lens.setFollow(true, at: at)
          lens.zoom = zoom
          let following = camera(sample)
          let frame = FrameLayout(shown: shown, sample: sample, follows: following.follows)
          let before = following.shifted(dx: frame.cameraShift.x, dy: frame.cameraShift.y)
          // The first drag event freezes the presented position. Later
          // events must not track a moving robot or reset accumulated pan.
          lens.setFollow(false, at: at)
          let fixed = camera(moved)
          precondition(!fixed.follows && before.span == fixed.span)
          precondition(hypot(before.center.x - fixed.center.x, before.center.y - fixed.center.y) < 1e-10)
          lens.pan = CGSize(width: -84, height: 72)
          lens.setFollow(false, at: moved)
          let pixel = camera(moved).project(at.x, at.y)
          precondition(abs(pixel.x - size.width / 2 + 84) < 1e-9)
          precondition(abs(pixel.y - size.height / 2 - 72) < 1e-9)
        }
      }
      lens.showWholeScene()
      precondition(!lens.follow && lens.fixedCentre == nil && lens.zoom == 1 && lens.pan == .zero)
    }
    print("SCENE_FOLLOW_OK toggle, pan, zoom, whole house, 30 top and isometric framing cases")
  }
}
