// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// As many columns of at least `minimum` as fit. The tiles of a last row that
/// is not full share its width, so that no place in the grid stays empty.
struct TileGrid: Layout {
  let minimum, spacing: CGFloat

  /// The width laid out in. A window that measures itself proposes an endless
  /// one: then every tile stands in one row.
  private func width(_ proposal: ProposedViewSize, _ count: Int) -> CGFloat {
    let width = proposal.replacingUnspecifiedDimensions().width
    return width.isFinite ? width : CGFloat(count) * (minimum + spacing) - spacing
  }

  private func frames(width: CGFloat, _ subviews: Subviews) -> [CGRect] {
    let columns = max(1, Int((width + spacing) / (minimum + spacing)))
    var frames = [CGRect](), y: CGFloat = 0
    for start in stride(from: 0, to: subviews.count, by: columns) {
      let row = start..<min(start + columns, subviews.count)
      let each = (width - spacing * CGFloat(row.count - 1)) / CGFloat(row.count)
      let proposal = ProposedViewSize(width: each, height: nil)
      let height = row.map { subviews[$0].sizeThatFits(proposal).height }.max() ?? 0
      for (i, _) in row.enumerated() {
        frames.append(CGRect(x: CGFloat(i) * (each + spacing), y: y, width: each, height: height))
      }
      y += height + spacing
    }
    return frames
  }

  func sizeThatFits(proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) -> CGSize {
    let width = self.width(proposal, subviews.count)
    return CGSize(width: width, height: frames(width: width, subviews).last?.maxY ?? 0)
  }

  func placeSubviews(in bounds: CGRect, proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) {
    for (subview, frame) in zip(subviews, frames(width: bounds.width, subviews)) {
      subview.place(
        at: CGPoint(x: bounds.minX + frame.minX, y: bounds.minY + frame.minY),
        proposal: ProposedViewSize(frame.size))
    }
  }
}
