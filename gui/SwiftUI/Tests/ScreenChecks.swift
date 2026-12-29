// SPDX-License-Identifier: Apache-2.0

/// The screens a session offers and the keys that reach them.
func checkScreens() {
  precondition(RobotScreen.offered(mcuViews: false) == [.simulation, .model, .physics])
  precondition(RobotScreen.offered(mcuViews: true) == [.simulation, .mcuFocus, .model, .physics])
  // A screen keeps its key when MCU Focus is not offered.
  precondition(RobotScreen.allCases.map(\.shortcut) == ["1", "2", "3", "4"])
  precondition(RobotScreen.allCases.filter(\.showsJoints) == [.model, .physics])
  // Every channel on its own, in the order of the other apps.
  precondition(
    ChannelList.shared.channels.map(\.id) == [
      "usart1_tx", "usart2_tx", "usart2_rx", "spi2_mosi", "spi2_miso", "imu_drdy", "encoder_left",
      "encoder_right", "keys", "bumper", "uart0_tx", "uart0_rx", "scanner",
    ])
  precondition(ChannelList.shared.channels.allSatisfy { !$0.title.isEmpty })
  precondition(Channel.spi.title == "SPI2")
  print("SCREENS_OK offered, keys, joints, channels")
}
