// SPDX-License-Identifier: Apache-2.0
import SwiftUI
import simd

extension SessionChecks {
  private static func luminance(_ rgb: Int) -> Double {
    func linear(_ v: Int) -> Double {
      let c = Double(v) / 255
      return c <= 0.04045 ? c / 12.92 : pow((c + 0.055) / 1.055, 2.4)
    }
    return 0.2126 * linear(rgb >> 16) + 0.7152 * linear(rgb >> 8 & 255) + 0.0722 * linear(rgb & 255)
  }
  /// WCAG contrast ratio of two sRGB colours.
  private static func contrast(_ a: Int, _ b: Int) -> Double {
    let x = luminance(a), y = luminance(b)
    return (max(x, y) + 0.05) / (min(x, y) + 0.05)
  }
  private static func lowest(_ colour: Int, over backgrounds: [Int]) -> Double {
    backgrounds.map { contrast(colour, $0) }.min()!
  }

  /// No image: the robot map's colour, and the true trail's, against every
  /// background they are drawn on, at 3:1 or more. The scene's backdrop is
  /// what `SceneViewport` uses (`SceneBackdrop`), the inset and the comparison's
  /// are what `RobotMapPicture` and `RobotMapComparisonPanes` paint.
  @MainActor static func checkMapContrast() {
    var worst = Double.infinity
    var report = [String]()
    func require(_ name: String, _ colour: Int, _ backgrounds: [Int]) {
      let ratio = lowest(colour, over: backgrounds)
      worst = min(worst, ratio)
      report.append(String(format: "%@ %.2f", name, ratio))
      precondition(ratio >= 3, "\(name): contrast \(ratio) < 3 for \(String(colour, radix: 16))")
    }
    // The scene. A mesh house is light in both appearances; the grid house
    // follows the theme (dark window: night). Walls of a grid house are not
    // listed: the map's walls lie on them and no one colour is 3:1 to caps
    // and floors alike.
    for (name, theme) in [("night", SceneTheme.night), ("day", SceneTheme.day)] {
      for mesh in [false, true] {
        let backdrop = SceneBackdrop(theme: theme, mesh: mesh)
        let kind = mesh ? "mesh" : name
        require("scene \(kind) map", backdrop.map, backdrop.surfaces)
        require("scene \(kind) mirrored ray", backdrop.mirrored, backdrop.surfaces)
        // The night theme's blue is the scene's old look on its dark floors:
        // 2:1 to 3:1 there, reported, not required.
        if mesh || theme.background == SceneTheme.day.background {
          require("scene \(kind) trail", backdrop.trail, backdrop.surfaces)
        } else {
          report.append(String(format: "scene night trail (as it was) %.2f", lowest(backdrop.trail, over: backdrop.surfaces)))
        }
      }
    }
    // The window in dark appearance over the mesh house: the map's colour
    // before this change was the palette's, light amber.
    let before = lowest(RobotMapPalette(.dark).believed, over: SceneBackdrop.meshSurfaces)
    report.append(String(format: "(before: dark window over the mesh %.2f)", before))
    // The brushes' paint over the same surfaces: the look the scene picks for
    // the backdrop (light paint over night's floors only), first pass and full.
    for (name, theme) in [("night", SceneTheme.night), ("day", SceneTheme.day)] {
      for mesh in [false, true] {
        let backdrop = SceneBackdrop(theme: theme, mesh: mesh)
        let look = BrushFloor.Look(dark: backdrop.isDark, overhead: false)
        var lowestBrush = Double.infinity
        for side in [true, false] {
          let pixel = look.colours(side: side)[side ? 255 : 1]
          let alpha = Double(pixel >> 24) / 255
          let paint = SIMD3(Double(pixel & 255), Double(pixel >> 8 & 255), Double(pixel >> 16 & 255)) / 255
          for floor in backdrop.surfaces {
            let bg = SIMD3(Double(floor >> 16), Double(floor >> 8 & 255), Double(floor & 255)) / 255
            func lum(_ c: SIMD3<Double>) -> Double {
              func f(_ v: Double) -> Double { v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4) }
              return 0.2126 * f(c.x) + 0.7152 * f(c.y) + 0.0722 * f(c.z)
            }
            let base = lum(bg)
            let result = lum(bg * (1 - alpha) + paint)
            lowestBrush = min(lowestBrush, (max(base, result) + 0.05) / (min(base, result) + 0.05))
          }
        }
        let kind = mesh ? "mesh" : name
        worst = min(worst, lowestBrush)
        report.append(String(format: "brush %@ %.2f", kind, lowestBrush))
        precondition(lowestBrush >= 3, "brush over \(kind): \(lowestBrush)")
      }
    }
    // The inset and the comparison's panes, in both appearances: the map's
    // colour over its panel (void), the house's floors, the wash of free cells.
    for scheme in [ColorScheme.light, .dark] {
      let palette = RobotMapPalette(scheme)
      let t = palette.theme
      let panes = [t.void, t.background, palette.free, t.defaultRoom] + t.rooms
      let kind = scheme == .dark ? "dark" : "light"
      require("panes \(kind) map", palette.believed, panes)
      if scheme == .light { require("panes light trail", t.trail, panes) }
      else { report.append(String(format: "panes dark trail (as it was) %.2f", lowest(t.trail, over: panes))) }
    }
    // The robot's rooms: the walls, the path and the trail on every tint, the
    // numbers on their plates, and the tints over a house and in the scene.
    for scheme in [ColorScheme.light, .dark] {
      let palette = RobotMapPalette(scheme)
      let kind = scheme == .dark ? "dark" : "light"
      let tints = scheme == .dark ? RobotRoomTint.dark : RobotRoomTint.light
      require("rooms \(kind) map", palette.believed, tints)
      if scheme == .light { require("rooms light trail", palette.theme.trail, tints) }
      require("rooms \(kind) number", palette.plateText, [palette.plate])
      precondition(contrast(palette.plateText, palette.plate) >= 4.5)
    }
    func mixed(_ tint: Int, _ alpha: Double, _ base: Int) -> Int {
      [16, 8, 0].reduce(0) { sum, shift in
        let c = Double(tint >> shift & 255) * alpha + Double(base >> shift & 255) * (1 - alpha)
        return sum | Int(c.rounded()) << shift
      }
    }
    for scheme in [ColorScheme.light, .dark] {
      let palette = RobotMapPalette(scheme)
      let floors = palette.theme.rooms + [palette.theme.defaultRoom, palette.free]
      let over = (scheme == .dark ? RobotRoomTint.dark : RobotRoomTint.light).flatMap { tint in
        floors.map { mixed(tint, RobotRoomTint.overHouse, $0) }
      }
      require("rooms over the house \(scheme == .dark ? "dark" : "light") map", palette.believed, over)
    }
    for (name, theme) in [("night", SceneTheme.night), ("day", SceneTheme.day)] {
      for mesh in [false, true] {
        let backdrop = SceneBackdrop(theme: theme, mesh: mesh)
        let under = (backdrop.isDark ? RobotRoomTint.dark : RobotRoomTint.light).flatMap { tint in
          backdrop.surfaces.map { mixed(tint, RobotRoomTint.inScene, $0) }
        }
        require("scene \(mesh ? "mesh" : name) map on rooms", backdrop.map, under)
      }
    }
    print(String(format: "MAP_CONTRAST_OK %.2f minimum required; ", worst) + report.joined(separator: "; "))
  }
}
