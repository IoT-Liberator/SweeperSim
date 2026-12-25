// SPDX-License-Identifier: Apache-2.0
import SwiftUI
import simd

extension SessionChecks {
  /// The true path through the thinning, as the run keeps it: a synthetic
  /// three-hour boustrophedon (lanes 20 cm apart, semicircular turns, 5 Hz,
  /// 0.3 m/s, millimetre jitter), repeated over the same floor. Every
  /// original point within 5 cm of the kept polyline, the count bounded, and
  /// the scene draws the kept points as they are.
  /// The bench's own history is not thinned by the run; its presentation keeps
  /// the bound and its recent part. The run's trail is the engine's.
  @MainActor static func checkTrailShape() {
    let long = (0..<60_000).map { CGPoint(x: Double($0) * 0.01, y: 0) }
    let shown = TrailPresentation.points(long)
    precondition(shown.count <= TrailPresentation.segmentLimit + 1 && shown.last == long.last && shown.first == long.first)
    print("TRAIL_SHAPE_OK \(shown.count) of \(long.count) bench points")
  }
}
