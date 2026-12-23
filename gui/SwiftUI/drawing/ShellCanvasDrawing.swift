// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

typealias Pt = CGPoint
typealias Box = CGRect
func p(_ x: Double, _ y: Double) -> Pt { .init(x: x, y: y) }
func box(_ x: Double, _ y: Double, _ w: Double, _ h: Double) -> Box {
  .init(x: x, y: y, width: w, height: h)
}
func ink(_ v: Int, _ alpha: Double = 1) -> Color {
  Color(
    .sRGB, red: Double(v >> 16) / 255, green: Double((v >> 8) & 255) / 255,
    blue: Double(v & 255) / 255, opacity: alpha)
}
/// A colour that takes its light or dark form from the window it is drawn in.
func adaptive(_ light: Int, _ dark: Int, _ alpha: Double = 1) -> Color {
  Color(
    nsColor: NSColor(name: nil) { appearance in
      let v = appearance.bestMatch(from: [.darkAqua, .aqua]) == .darkAqua ? dark : light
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
  func oval(_ x: Double, _ y: Double, _ rx: Double, _ ry: Double, _ col: Color) {
    fill(Path(ellipseIn: box(x - rx, y - ry, rx * 2, ry * 2)), with: .color(col))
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
