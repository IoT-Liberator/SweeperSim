// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// A window measures its content in an endless width before it is shown.
@MainActor func checkTileGrid() {
  let grid = TileGrid(minimum: 118, spacing: 8) { ForEach(0..<5) { _ in Color.clear.frame(height: 40) } }
  let measured = NSHostingController(rootView: grid)
  let endless = measured.sizeThatFits(in: CGSize(width: CGFloat.infinity, height: CGFloat.infinity))
  precondition(endless.width.isFinite && endless.height == 40, "five tiles in one row: \(endless)")
  let narrow = measured.sizeThatFits(in: CGSize(width: 250, height: 1000))
  precondition(narrow.height == 136, "two, two and one: \(narrow)")
  print("TILE_GRID_OK \(endless) \(narrow)")
}
