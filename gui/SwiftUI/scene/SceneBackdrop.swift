// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What is really behind the drawings the scene lays over the scene: the
/// robot's map, the trail and the brushes. A scene made from a grid takes the
/// scene theme (night or day). A scene with a mesh draws
/// the mesh's own surfaces, light in both appearances, whatever the theme.
struct SceneBackdrop {
  let theme: SceneTheme
  let mesh: Bool

  init(theme: SceneTheme, mesh: Bool) {
    self.theme = theme
    self.mesh = mesh
  }

  /// Dark enough that light paint reads on it.
  var isDark: Bool { !mesh && theme.background == SceneTheme.night.background }

  /// The robot's map: the Linux domain's amber, light over a dark floor, deep
  /// over a light one (burnt orange on the day theme; rust on the pale mesh
  /// surfaces, where the day's orange is only 2:1 to 4:1).
  var map: Int { mesh ? Self.rust : isDark ? RobotMapPalette.onDark : RobotMapPalette.onLight }
  /// The part of a ray that a pane of glass turned: lemon over a dark floor,
  /// magenta over a light one; apart from the rays, the trail and the robot's map
  /// also without red and green.
  var mirrored: Int { isDark ? 0xfff000 : 0x800070 }
  /// The point cloud: a teal, as the rays that found the points, light over a
  /// dark floor and deep over a light one.
  var cloud: Int { isDark ? 0x8ff5e4 : 0x00423d }
  /// The true trail: the theme's blue, a deep blue over the mesh's surfaces.
  var trail: Int { mesh ? Self.deepBlue : theme.trail }

  static let rust = 0x6c2e06
  static let deepBlue = 0x083a8a
  /// The light surfaces of the default scene mesh that the layers lie on, from its
  /// display file (floors, tiles, pale planks, wall faces), 0x9a9181 darkest.
  /// The dark planks (0x92683f to 0xa27c57) are not among them: no single
  /// amber is 3:1 to a brown of its own hue and to cream.
  static let meshSurfaces = [
    0x9a9181, 0xd1c4af, 0xacaaa1, 0xe8e5da, 0xb9b6b0, 0xa4a29b, 0xcac7bd, 0xaba197, 0xe7dacc,
    0xa79b90, 0xe1d2c3, 0xaa9e90, 0xe5d6c3, 0xc1beb6, 0xdedbd2, 0xfaf6ee, 0xd19c68, 0xdba978,
    0xc68e58, 0xd2a173, 0xcd9562, 0xb69b7e,
  ]
  /// What the layers lie on in this backdrop.
  var surfaces: [Int] {
    mesh ? Self.meshSurfaces : theme.rooms + [theme.defaultRoom, theme.background, theme.void]
  }
}
