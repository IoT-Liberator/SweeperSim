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
let paper = adaptive(0xf6f8fa, 0x1b222c)
struct Palette {
  let dark: Bool
  /// The colours follow the window's appearance and `dark` is not consulted.
  var followsWindow = false
  private func tone(_ light: Int, _ night: Int) -> Color {
    followsWindow ? adaptive(light, night) : ink(dark ? night : light)
  }
  var back: Color { tone(0xffffff, 0x171e27) }
  var side: Color { tone(0xeff2f5, 0x202832) }
  var bar: Color { tone(0xf9fafc, 0x262f3b) }
  var line: Color { tone(0xd7dfe6, 0x36414d) }
  var text: Color { tone(0x182535, 0xe9f0f8) }
  var sub: Color { tone(0x576a7f, 0xa6b6c8) }
  var accent: Color { tone(0x0878e7, 0x62baff) }
  var aqua: Color { tone(0x008f82, 0x4fe0ca) }
  var warm: Color { tone(0xd07119, 0xffb568) }
  var purple: Color { tone(0x8960d7, 0xc3a3ff) }
}
extension GraphicsContext {
  func seg(_ pts: [Pt], _ col: Color, _ w: Double = 1, _ dash: [CGFloat] = []) {
    var path = Path()
    path.addLines(pts)
    stroke(
      path, with: .color(col),
      style: .init(lineWidth: w, lineCap: .round, lineJoin: .round, dash: dash))
  }
  func poly(_ pts: [Pt], _ col: Color) {
    var path = Path()
    path.addLines(pts)
    path.closeSubpath()
    fill(path, with: .color(col))
  }
  func rect(_ x: Double, _ y: Double, _ w: Double, _ h: Double, _ col: Color, _ r: Double = 0) {
    fill(Path(roundedRect: box(x, y, w, h), cornerRadius: r), with: .color(col))
  }
  func oval(_ x: Double, _ y: Double, _ rx: Double, _ ry: Double, _ col: Color) {
    fill(Path(ellipseIn: box(x - rx, y - ry, rx * 2, ry * 2)), with: .color(col))
  }
  func edge(_ x: Double, _ y: Double, _ rx: Double, _ ry: Double, _ col: Color, _ w: Double = 1) {
    stroke(Path(ellipseIn: box(x - rx, y - ry, rx * 2, ry * 2)), with: .color(col), lineWidth: w)
  }
  func label(
    _ text: String, _ x: Double, _ y: Double, _ size: Double, _ c: Color,
    _ weight: Font.Weight = .regular, _ anchor: UnitPoint = .center, _ mono: Bool = false
  ) {
    draw(
      Text(text).font(.system(size: size, weight: weight, design: mono ? .monospaced : .default))
        .foregroundStyle(c), at: p(x, y), anchor: anchor)
  }
  func cylinder(
    _ x: Double, _ y: Double, _ r: Double, _ k: Double, _ h: Double, _ colors: [Color], _ top: Color
  ) {
    let ry = r * k
    var side = Path(ellipseIn: box(x - r, y - ry + h, 2 * r, ry * 2))
    side.addRect(box(x - r, y, 2 * r, h))
    fill(
      side,
      with: .linearGradient(.init(colors: colors), startPoint: p(x - r, y), endPoint: p(x + r, y)))
    oval(x, y, r, ry, top)
  }
  func dots(_ size: CGSize, _ color: Color) {
    for x in stride(from: 8, to: Int(size.width), by: 19) {
      for y in stride(from: 7, to: Int(size.height), by: 19) {
        oval(Double(x), Double(y), 0.72, 0.72, color)
      }
    }
  }
}
let enamel = [0x9daebd, 0xc0cfd9, 0xfdfdfc, 0xecf1f3, 0xa0b1c2, 0x8497a7].map { ink($0) }
let rubber = [0x18212e, 0x495867, 0x283646, 0x131e2d].map { ink($0) }
let red = [0x821f31, 0xec494a, 0xff8069, 0xc32135, 0x84112b].map { ink($0) }
// Stylized S50 shell for the design preview. No measured mesh or component placement.
func vacuum(_ ctx: GraphicsContext, _ at: Pt, _ scale: Double, _ k: Double, _ open: Bool = false) {
  var g = ctx
  g.translateBy(x: at.x, y: at.y)
  g.scaleBy(x: scale, y: scale)
  let r = 205.0
  var soft = g
  soft.addFilter(.blur(radius: 12))
  soft.oval(2, 70, 201, 195 * k, ink(0x0c243d, 0.29))
  g.oval(0, 66, 182, 175 * k, ink(0x152538, 0.39))
  g.cylinder(0, 51, 196, k, 16, rubber, ink(0x526372))
  g.cylinder(0, 32, r, k, 24, enamel, ink(0xc6d4df))
  g.cylinder(0, 28, r + 0.5, k, 5, rubber, ink(0x8597a7))
  g.cylinder(0, 0, r, k, 29, enamel, ink(0xf9fbff))
  g.edge(0, 0, r, k * r, ink(0x98acba), 0.95)
  g.edge(0, 0, r - 4, k * (r - 4), .white, 3)
  for i in 0..<24 {
    let a = Double(i) * 0.019 + 0.36
    g.seg(
      [p(r * cos(a), r * k * sin(a) + 7), p(r * cos(a), r * k * sin(a) + 21)], ink(0x4b6175), 1.6)
  }
  g.rect(-72, r * k + 1, 63, 21, ink(0x40525d), 7)
  g.rect(-70, r * k + 2, 59, 17, ink(0x121e2c), 6)
  g.rect(-62, r * k + 6, 32, 1.8, ink(0x62798c), 1)
  g.oval(-26, r * k + 10, 4, 4, ink(0x2e414e))
  if open {
    g.oval(0, 0, 193, 193 * k, ink(0x9baebe))
    g.oval(0, 4, 192, 189 * k, ink(0xd5dfe6))
    g.edge(0, 1, 184, 184 * k, ink(0x95aab9), 1)
    g.edge(0, 6, 180, 180 * k, .white, 2)
    for dir in [-1.0, 1.0] {
      var a = g
      a.translateBy(x: dir * 142, y: 7)
      a.rect(-26, -52, 52, 111, ink(0x687d8c), 14)
      a.rect(-22, -62, 44, 114, ink(0x172837), 12)
      for i in 0..<13 {
        let y = Double(i) * 8 - 54
        a.seg([p(-18, y), p(0, y + 3), p(18, y)], ink(0x536270), 4)
      }
      a.rect(-8, 66, 16, 6, .white, 2)
      a.oval(0, 69, 2, 2, ink(0x566879))
      g.rect(dir * 95 - 19, -26, 38, 61, ink(0x8599ac), 4)
      for j in 0..<4 {
        g.seg(
          [p(dir * 95 - 16, Double(j) * 8 + 1), p(dir * 95 + 16, Double(j) * 8 + 1)], ink(0xb9cad5),
          3)
      }
      for j in 0..<4 {
        let u = Double(j) * 0.58 + 0.26
        let xx = dir * 172 * sin(u)
        let yy = 172 * k * cos(u)
        g.oval(xx, yy, 5, 4, ink(0x8295a8))
        g.oval(xx, yy, 3, 2.4, .white)
      }
    }
    g.rect(-69, -77, 138, 39, ink(0x3e5365), 7)
    for i in 0..<6 { g.rect(-64 + Double(i) * 22, -75, 18, 33, ink(0x61798f), 4) }
    for j in 0..<4 {
      let xx = -112 + Double(j) * 6
      g.seg(
        [p(-137, -43), p(xx, -74), p(-65, -57), p(-57, 27)],
        [ink(0xe25947), ink(0xf5b847), ink(0x48677f), ink(0x1e2b38)][j], 2)
    }
    var a = g
    a.translateBy(x: 0, y: 30)
    a.scaleBy(x: 1, y: k)
    let board = [
      p(-105, -62), p(90, -62), p(110, -38), p(110, 44), p(78, 75), p(-74, 75), p(-105, 43),
      p(-105, -62),
    ]
    a.poly(board, ink(0x0b5b58))
    a.seg(board, ink(0x24907a), 4)
    for i in 0..<12 {
      let y = Double(i) * 7 - 36
      a.seg(
        [p(-91, y), p(-57, y), p(-47, y + 9), p(39, y + 9), p(59, y - 10), p(97, y - 10)],
        ink(0x58ab88), 0.9)
    }
    for i in 0..<6 {
      let x = Double(i) * 32 - 90
      a.rect(x, -60, 23, 13, ink(0xeee9d9), 1)
      for j in 0..<4 { a.rect(x + 3 + Double(j) * 5, -57, 2, 6, ink(0xafa594)) }
      a.rect(x + 4, 54, 18, 12, ink(0xd9e1d6), 2)
    }
    for i in 0..<6 {
      let x = Double(i) * 8 - 89
      for y in [-22.0, -11, 0, 11, 22] { a.rect(x, y, 5, 7, ink(0xd8c49b), 0.6) }
    }
    for i in 0..<18 {
      let dd = Double(i) * 3 - 26
      a.rect(dd, -34, 1.5, 65, ink(0xdbdad1))
      a.rect(-35, dd, 68, 1.6, ink(0xd5d8ce))
    }
    a.rect(-29, -29, 58, 56, ink(0x111f2a), 3)
    a.rect(-27, -27, 54, 52, ink(0x253641), 2)
    a.label("STM32", 0, 0, 11, ink(0xd5e7ee), .semibold)
    a.oval(-22, -21, 2.5, 2.5, ink(0x8c9ca3))
    a.rect(46, 8, 27, 25, ink(0x15212b), 3)
    a.label("IMU", 59, 20, 8, .white, .medium)
    for j in 0..<3 {
      a.oval(48 + Double(j) * 18, -17, 7, 7, ink(0x91a7a4))
      a.oval(48 + Double(j) * 18, -19, 6, 6, ink(0xd5dfdd))
    }
    g.oval(0, 107, 21, 14, ink(0x718493))
    g.oval(0, 105, 19, 12, ink(0xf0f6fa))
    g.rect(-7, 93, 14, 23, ink(0x30475a), 5)
  } else {
    g.edge(0, 0, 195, 195 * k, ink(0xc5cfd7), 1.3)
    g.seg([p(-192, -34 * k), p(192, -34 * k)], ink(0xb3c3cf), 1)
    g.rect(-43, 108 * k, 86, 32 * k, ink(0xc0ccd3), 12 * k)
    g.rect(-41, 110 * k, 82, 28 * k, ink(0xf4f8fa), 12 * k)
    g.edge(0, 124 * k, 10, 10 * k, ink(0xa9bbc7), 1)
    for sign in [-1.0, 1.0] { g.oval(27 * sign, 124 * k, 4, 4 * k, ink(0xb8c6cf)) }
    var a = g
    a.translateBy(x: 0, y: 59 * k)
    a.scaleBy(x: 1, y: k)
    a.label("roborock", 0, 0, 13, ink(0x95a0a9), .semibold)
  }
  let y = (open ? -105.0 : -51.0) * k
  g.oval(2, y + 5, 57, 51 * k, ink(0x253648, 0.17))
  g.cylinder(0, y - 3, 53, k, 8, enamel, ink(0xe6edf2))
  g.cylinder(0, y - 24, 45, k, 21, rubber, ink(0x111a26))
  g.cylinder(0, y - 24, 40, k, 19, red, ink(0xeb4545))
  g.cylinder(0, y - 33, 51, k, 11, enamel, ink(0xffffff))
  g.edge(0, y - 33, 49, 49 * k, ink(0xd2dbe1), 1)
  g.edge(0, y - 33, 41, 41 * k, ink(0xe3e9ee), 2)
}
