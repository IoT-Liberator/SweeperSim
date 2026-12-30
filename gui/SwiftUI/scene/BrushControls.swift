// SPDX-License-Identifier: Apache-2.0

/// Visibility and enablement of the two layer controls before a session.
/// The Rust view owns the sweeps and the brush positions, radii and speeds.
struct BrushControls {
  let main, side: Bool

  init(_ geometry: RobotGeometry) {
    main = geometry.mainBrush != nil
    side = !geometry.sideBrushes.isEmpty
  }
}

/// Which brushes turn. A stopped motor never joins two active spans.
struct BrushDrive: Equatable {
  var main: Bool
  var side: Bool
  static let off = BrushDrive(main: false, side: false)

  /// A preview has no elapsed time on its first frame or immediately on
  /// resuming. Keep the display link alive until the next simulated turn.
  func needsFrames(changed: Bool) -> Bool { changed || self != .off }
}
