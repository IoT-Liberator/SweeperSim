// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

// Short drawing calls and the adaptive colours for the canvases.

typealias Pt = CGPoint
typealias Box = CGRect
func p(_ x: Double, _ y: Double) -> Pt { .init(x: x, y: y) }
func box(_ x: Double, _ y: Double, _ w: Double, _ h: Double) -> Box {
  .init(x: x, y: y, width: w, height: h)
}
/// `rgb` as increased contrast has it: further from the window it lies on,
/// towards black on a light one and white on a dark one.
func strengthened(_ rgb: Int, dark: Bool) -> Int {
  [16, 8, 0].reduce(0) { sum, shift in
    let c = Double(rgb >> shift & 255)
    return sum | Int((c + ((dark ? 255 : 0) - c) * 0.35).rounded()) << shift
  }
}

/// The form of a colour for a window of appearance `match`: its light or dark
/// one, and the stronger one of it under increased contrast. macOS has the
/// appearances of increased contrast only while that is on.
func form(of light: Int, _ dark: Int, in match: NSAppearance.Name?) -> Int {
  switch match {
  case .darkAqua?: dark
  case .accessibilityHighContrastAqua?: strengthened(light, dark: false)
  case .accessibilityHighContrastDarkAqua?: strengthened(dark, dark: true)
  default: light
  }
}

/// A colour that takes its form from the window it is drawn in.
func adaptive(_ light: Int, _ dark: Int, _ alpha: Double = 1) -> Color {
  Color(
    nsColor: NSColor(name: nil) { appearance in
      let v = form(
        of: light, dark,
        in: appearance.bestMatch(from: [
          .aqua, .darkAqua, .accessibilityHighContrastAqua, .accessibilityHighContrastDarkAqua,
        ]))
      return NSColor(
        srgbRed: CGFloat(v >> 16) / 255, green: CGFloat((v >> 8) & 255) / 255,
        blue: CGFloat(v & 255) / 255, alpha: alpha)
    })
}
let blue = adaptive(0x0878e7, 0x62baff)
let turquoise = adaptive(0x008f82, 0x4fe0ca)
let orange = adaptive(0xd07119, 0xffb568)
let violet = adaptive(0x8960d7, 0xc3a3ff)
extension GraphicsContext {
  func seg(_ pts: [Pt], _ col: Color, _ w: Double = 1, _ dash: [CGFloat] = []) {
    var path = Path()
    path.addLines(pts)
    stroke(
      path, with: .color(col),
      style: .init(lineWidth: w, lineCap: .round, lineJoin: .round, dash: dash))
  }
  func rect(_ x: Double, _ y: Double, _ w: Double, _ h: Double, _ col: Color, _ r: Double = 0) {
    fill(Path(roundedRect: box(x, y, w, h), cornerRadius: r), with: .color(col))
  }
  func label(
    _ text: String, _ x: Double, _ y: Double, _ size: Double, _ c: Color,
    _ weight: Font.Weight = .regular, _ anchor: UnitPoint = .center, _ mono: Bool = false
  ) {
    draw(
      Text(text).font(.system(size: size, weight: weight, design: mono ? .monospaced : .default))
        .foregroundStyle(c), at: p(x, y), anchor: anchor)
  }
}
