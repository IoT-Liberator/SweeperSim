// SPDX-License-Identifier: Apache-2.0
import Foundation
import simd

/// Where the scene view puts the lidar layers in depth, so that a ray or an
/// echo point behind a wall or a piece of furniture is hidden by it, and one
/// that lies on a visible face is not eaten by it.
///
/// Rays, echoes and the cloud's points have their own heights. The robot's
/// map and, without a turning head's own figure, the live beam sit at the
/// height the scanner measures at: the engine's own figure for the sweep (the
/// snapshot's `scannerZ`, the optical plane in the mesh's own vertical frame,
/// tilt included), else the robot description's lens height, else the height
/// the scene always drew them at. The display mesh compresses heights only
/// above its cut (true height 0.30 m), far over the scanner, so the figures
/// need no correction.
///
/// SceneKit has no polygon offset, so the depth bias is a move of the
/// vertices along the view ray towards the camera. In an orthographic view
/// that changes the depth and nothing else: the picture is the same.
struct LidarDepth {
  /// What the layers were drawn at before the height was known.
  static let assumedHeight = 0.085
  /// Metres towards the camera for rays, the fan and the live beam: enough
  /// for a ray that ends on a face not to flicker against it.
  static let lineBias = 0.012
  /// The bias of an echo point is limited to 5 cm: no body is thinner, so a
  /// point behind one never shows through it (the front of anything it hides
  /// behind lies at least its thickness in front of the point's depth).
  static let pointBiasRange = 0.02...0.05

  let height: Double
  /// Unit vector from the scene towards the camera.
  let toCamera: SIMD3<Double>
  /// Looking straight down.
  let overhead: Bool

  /// The measured height, else the described one, else the assumed one.
  static func height(measured: Double?, described: Double?) -> Double {
    [measured, described].lazy.compactMap { $0 }.first { $0.isFinite && $0 > 0 } ?? assumedHeight
  }

  static func isOverhead(elevation: Double) -> Bool { elevation > .pi / 2 - 1e-6 }

  /// The bias of a point marker of this radius in metres: twice its size, so
  /// that a marker centred on a face turned 55 degrees from the view lies
  /// wholly in front of it, within the limits above.
  static func pointBias(radius: Double) -> Double {
    min(pointBiasRange.upperBound, max(pointBiasRange.lowerBound, 2.2 * radius))
  }

  /// The move that carries a vertex `bias` metres towards the camera.
  func lift(_ bias: Double) -> SIMD3<Double> { toCamera * bias }

  /// A marker for an echo at `place`: a square facing the camera of the
  /// given radius, lifted towards the camera. From straight above it is the
  /// flat square it always was.
  func marker(at place: SIMD3<Double>, radius: Double, right: SIMD3<Double>, up: SIMD3<Double>)
    -> [SIMD3<Double>]
  {
    let centre = place + lift(Self.pointBias(radius: radius))
    return [(-1.0, -1.0), (1, -1), (1, 1), (-1, 1)].map { s, t in
      centre + right * (s * radius) + up * (t * radius)
    }
  }

  /// Echo points are tested against the scene in the oblique view. From
  /// straight above, every point on a wall's face lies under the wall's own
  /// top, which would hide the very echoes the view is for: there they stay
  /// drawn over everything, as they always were.
  var testsPoints: Bool { !overhead }
}
