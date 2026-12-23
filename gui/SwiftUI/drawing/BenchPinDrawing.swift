// SPDX-License-Identifier: Apache-2.0
import Foundation
import SwiftUI

func bench(_ g: GraphicsContext, _ s: CGSize, _ t: Palette, live: Bool = false, focus: Int = 0) {
  g.dots(s, ink(0xa6b7c8, 0.55))
  var a = g
  a.translateBy(x: s.width / 2, y: s.height / 2 - 9)
  let k = live ? min(s.width / 968, (s.height - 65) / 423) : s.width / 968
  a.scaleBy(x: k, y: k)
  a.edge(0, 39, 275, 178, ink(0x739bb8, 0.4))
  a.edge(0, 39, 284, 184, ink(0x739bb8, 0.24))
  a.seg([p(-302, 39), p(302, 39)], ink(0x7796b6, 0.35), 1, [4, 5])
  a.seg([p(0, -195), p(0, 231)], ink(0x7796b6, 0.35), 1, [4, 5])
  vacuum(a, p(0, -5), 1.19, 0.658, true)
  if live && focus != 0 {
    let imu = focus == 4 || focus == 5
    let x = imu ? 70.0 : -24.0
    let y = imu ? 46.0 : 43.0
    let color = imu ? t.aqua : t.accent
    a.oval(x, y, 24, 24, color.opacity(0.20))
    a.edge(x, y, 20, 20, color, 2)
  }
  func pin(
    _ x: Double, _ y: Double, _ xx: Double, _ yy: Double, _ title: String, _ descr: String,
    _ color: Color
  ) {
    let sign: Double = xx < 0 ? -1 : 1
    let end = xx - sign * 12
    a.seg(
      [p(x, y), p(x + sign * 40, y), p(x + sign * (abs(y - yy) + 40), yy), p(end, yy)], color, 1.35)
    a.oval(x, y, 7, 7, .white)
    a.oval(x, y, 5, 5, color)
    a.oval(end, yy, 2.4, 2.4, color)
    let anchor: UnitPoint = xx < 0 ? .trailing : .leading
    a.label(title, xx, yy - 5, 16, t.text, .semibold, anchor)
    a.label(descr, xx, yy + 15, 13, color, .medium, anchor)
  }
  pin(-3, -119, -329, -156, "LiDAR", live ? "R16 · inactive" : "UART1", t.sub)
  pin(-171, 9, -329, -8, "Left encoder", "EXTI", t.sub)
  pin(-24, 43, -329, 139, "STM32F103", "USART2 · DMA", t.accent)
  pin(70, 46, 325, -105, "IMU Bosch", "SPI2 · DRDY", t.aqua)
  pin(168, 14, 325, 27, "Right wheel", "PWM", t.sub)
  pin(73, 175, 325, 161, "Bumper", "GPIO", t.sub)
}
