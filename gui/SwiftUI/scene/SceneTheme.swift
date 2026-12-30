// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit

/// A colour of the scene, from 0xRRGGBB.
func paint(_ rgb: Int, _ alpha: Double = 1) -> NSColor {
  NSColor(
    srgbRed: CGFloat(rgb >> 16) / 255, green: CGFloat((rgb >> 8) & 255) / 255,
    blue: CGFloat(rgb & 255) / 255, alpha: alpha)
}

func surface(_ rgb: Int, _ alpha: Double = 1) -> SCNMaterial {
  let m = SCNMaterial()
  m.lightingModel = .constant
  m.diffuse.contents = paint(rgb, alpha)
  m.isDoubleSided = true
  m.writesToDepthBuffer = alpha == 1
  return m
}

/// The colours of the scene and of what is drawn over it. The night set and
/// its light counterpart, the day set, with the data colours dark enough to stand out from the floor (3:1 and more).
struct SceneTheme {
  var background, void, defaultRoom, grid, shade, rim, wallRight, wallLeft, wallCap: Int
  var gridAlpha, shadeAlpha: Double
  var rooms: [Int]
  var lip, tread: Int
  /// Lidar: older rays, recent rays, newest ray, echo points, trail, the
  /// translucent fan, the ring round the robot.
  var rayOld, rayNear, rayNewest, hit, trail, fan, ring: Int
  var rayOldAlpha, rayNearAlpha, fanAlpha: Double

  static let night = SceneTheme(
    background: 0x142234, void: 0x243548, defaultRoom: 0x455b70, grid: 0xa7c8e3,
    shade: 0x1b2f48, rim: 0x24374b, wallRight: 0x7991ab, wallLeft: 0x4e6987, wallCap: 0xc3d3e2,
    gridAlpha: 0.24, shadeAlpha: 0.42,
    rooms: [
      0x52667c, 0x4e6378, 0x485b70, 0x355868, 0x566879, 0x405e71, 0x54667b, 0x50687c, 0x43576d,
      0x526478,
    ],
    lip: 0xff484f, tread: 0x522940,
    rayOld: 0x24f5da, rayNear: 0x5effee, rayNewest: 0xffffff, hit: 0xffbf55, trail: 0x3da4ff,
    fan: 0x35ffee, ring: 0x66fff1, rayOldAlpha: 0.30, rayNearAlpha: 0.68, fanAlpha: 0.13)

  static let day = SceneTheme(
    background: 0xe9eef4, void: 0xd3dce6, defaultRoom: 0xd9e2ec, grid: 0x6f86a0,
    shade: 0x8095ad, rim: 0xaab9c9, wallRight: 0x93a6ba, wallLeft: 0x7c92a9, wallCap: 0x586c82,
    gridAlpha: 0.22, shadeAlpha: 0.30,
    rooms: [
      0xdfe7ef, 0xdbe5ee, 0xd6e0ea, 0xd2e4e8, 0xdce3ec, 0xd5e4ea, 0xdde5ee, 0xdae4ed, 0xd4dde8,
      0xdfe6ee,
    ],
    lip: 0xd62839, tread: 0xe3c4cf,
    rayOld: 0x0b8a7e, rayNear: 0x0a7a70, rayNewest: 0x064e48, hit: 0xc2570a, trail: 0x0a5fd0,
    fan: 0x0b8a7e, ring: 0x0a7a70,
    // Opaque: SceneKit adds a colour that carries its own alpha to what is
    // behind it, and on a pale floor a see-through ray comes out white.
    rayOldAlpha: 1, rayNearAlpha: 1, fanAlpha: 0.12)
}
