// SPDX-License-Identifier: Apache-2.0

/// Visibility and enablement of the two layer controls before a session.
/// The Rust view owns the sweeps and the brush positions, radii and speeds.
struct BrushControls {
  let main, side: Bool
  let sides: Int

  init(_ geometry: RobotGeometry) {
    main = geometry.mainBrush != nil
    side = !geometry.sideBrushes.isEmpty
    sides = geometry.sideBrushes.count
  }
}
