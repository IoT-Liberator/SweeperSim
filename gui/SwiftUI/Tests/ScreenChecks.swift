// SPDX-License-Identifier: Apache-2.0
import Foundation

/// The screens a session offers and the keys that reach them.
func checkScreens() {
  precondition(RobotScreen.offered(mcuViews: false) == [.simulation, .model, .physics])
  precondition(RobotScreen.offered(mcuViews: true) == [.simulation, .mcuFocus, .model, .physics])
  // A screen keeps its key when MCU Focus is not offered.
  precondition(RobotScreen.allCases.map(\.command.label) == ["⌘1", "⌘2", "⌘3", "⌘4"])
  checkShortcuts()
  precondition(RobotScreen.allCases.filter(\.showsJoints) == [.model, .physics])
  // Every channel on its own, in the order of the other apps.
  precondition(
    ChannelList.shared.channels.map(\.id) == [
      "usart1_tx", "usart2_tx", "usart2_rx", "spi2_mosi", "spi2_miso", "imu_drdy", "encoder_left",
      "encoder_right", "keys", "bumper", "uart0_tx", "uart0_rx", "scanner",
    ])
  checkBoardSample()
  print("SCREENS_OK offered, keys, joints, channels")
}

/// Every command of the menus has its key in data/shortcuts.json, and every
/// key there for the Mac has its command.
func checkShortcuts() {
  precondition(AppCommand.allCases.allSatisfy { $0.shortcut != nil })
  let data = try! JSONSerialization.jsonObject(with: Data(SharedData.shortcuts.utf8))
  let commands = (data as! [String: [[String: Any]]])["commands"]!
  let ours = commands.filter { $0["mac"] != nil }.map { $0["command"] as! String }
  precondition(ours.sorted() == AppCommand.allCases.map(\.rawValue).sorted())
  precondition(AppCommand.inspector.label == "⇧⌘I" && AppCommand.robotColumn.label == "⌥⌘I")
  precondition(AppCommand.zoomIn.otherShortcuts.count == 1)
}

/// The list of peripherals of gui/shared/data/board-sample.json, which the
/// other apps are held to as well.
func checkBoardSample() {
  let data = try! Data(contentsOf: URL(fileURLWithPath: "gui/shared/data/board-sample.json"))
  let sample = try! JSONSerialization.jsonObject(with: data) as! [String: [String: Any]]
  for (name, want) in sample {
    let robot = try! RobotCatalog.robot(name)
    let board = robot.boardNames
    for key in ["clock", "link_dma"] {
      precondition(board[key] == want[key] as? String, "\(name) \(key): \(board[key] ?? "none")")
    }
    let rows = (want["rows"] as! [Any]).map { $0 as? String }
    let got = ChannelList.shared.rowNames(board, lidar: robot.geometry.lidar != nil)
    precondition(got == rows, "\(name): \(got)")
  }
  precondition(Channel.spi.title(try! RobotCatalog.robot("roborock_s50").boardNames) == "SPI2")
}
