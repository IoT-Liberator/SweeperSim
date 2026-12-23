// SPDX-License-Identifier: Apache-2.0
import Foundation
import simd

/// Where everything that moves with the robot goes in one frame, from the one
/// state that is presented in it. The SceneKit render loop (chassis, ring,
/// follow camera, the trail's end, the beam) and the SwiftUI overlays that
/// belong to the house's coordinates take their offsets from the same
/// `FrameLayout`, so that no layer is placed from another instant than the
/// camera.
///
/// One writer places the camera. SwiftUI redraws (`updateNSView`, fifteen or
/// more a second while a run reports) only record the camera they made for
/// the POSE sample they hold, which is up to 0.2 s old; `FrameDriver.apply`,
/// the render loop, writes the lens each frame as that camera plus
/// `cameraShift`. A SwiftUI redraw that wrote the lens itself would show the
/// sample's stale centre for one frame, displaced by speed times the age.
struct FrameLayout {
  let chassis: SIMD3<Double>
  let ring: SIMD2<Double>
  /// Added to the centre of the camera that was made for `sample`. Zero unless
  /// the camera follows the robot.
  let cameraShift: SIMD2<Double>

  init(shown: PoseSource.Shown?, sample: SIMD2<Double>, follows: Bool) {
    let at = shown.map { SIMD2($0.x, $0.y) } ?? sample
    chassis = SIMD3(at.x, at.y, shown?.z ?? 0)
    ring = at
    cameraShift = follows ? at - sample : .zero
  }
}
