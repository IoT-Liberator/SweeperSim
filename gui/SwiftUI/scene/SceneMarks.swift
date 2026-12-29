// SPDX-License-Identifier: Apache-2.0
import CoreGraphics

/// The scale bar's length for a view.
enum ScaleBar {
  private static let steps: [Double] = [2, 1, 0.5, 0.25, 0.1, 0.05]

  /// The longest step that takes less than 0.18 of the width, as on the other apps.
  static func metres(pointsPerMetre: Double, width: Double) -> Double {
    steps.first { $0 * pointsPerMetre < width * 0.18 } ?? steps.last!
  }

  static func title(_ metres: Double) -> String { String(format: "%g m", metres) }
}

/// Which of the labels on the scene are written: a small view has no place for
/// all of them.
enum SceneLabels {
  static func box(_ centre: CGPoint, _ size: CGSize) -> CGRect {
    CGRect(x: centre.x - size.width / 2, y: centre.y - size.height / 2, width: size.width, height: size.height)
  }

  /// For each box, in order of rank: whether it is wholly inside the view and
  /// covers none written before it.
  static func kept(_ boxes: [CGRect], in view: CGSize) -> [Bool] {
    let bounds = CGRect(origin: .zero, size: view)
    var written = [CGRect]()
    return boxes.map { box in
      guard bounds.contains(box), !written.contains(where: { $0.intersects(box) }) else { return false }
      written.append(box)
      return true
    }
  }
}
