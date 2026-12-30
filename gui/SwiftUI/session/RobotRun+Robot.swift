// SPDX-License-Identifier: Apache-2.0
import Foundation

private struct NamesAsk: Encodable {
  let board: [String: String]
  let lidar: Bool
}

/// What the chosen robot and processors have, for the views to offer.
extension RobotRun {
  var hasBoard: Bool { chosen.board }
  var hasLinux: Bool { chosen.linux }
  /// The description gives the robot a processor of its own that drives, with its
  /// console, clock and diagram, whatever runs it. A view of something the robot
  /// does not have is not shown.
  var motorController: Bool { chosen.motorController }
  /// Its board names the pin of the IMU's data-ready edges.
  var dataReadyNamed: Bool { motorController && board["ready"] != nil }
  /// There is an MCU console: that processor's, or what goes over the link to
  /// one that the run stands in for.
  var hasMcuConsole: Bool { motorController || runHasMcuConsole }
  var board: [String: String] { robot.engine?.boardNames ?? [:] }
  var hasLidar: Bool { (try? geometry.get())?.lidar != nil }
  /// What its channels and peripherals are called.
  var names: ChannelNames {
    let (board, lidar) = (board, hasLidar)
    if let named = namedChannels, named.board == board, named.lidar == lidar { return named.names }
    let names = AppWords.read(ChannelNames.self, "names", NamesAsk(board: board, lidar: lidar)) ?? ChannelNames()
    namedChannels = (board, lidar, names)
    return names
  }
  /// Its pins are there to analyze: on an emulated board and on the bench.
  var hasAnalyzer: Bool { chosen.logicAnalyzer }
  /// The run tells the robot's own map.
  var tellsMap: Bool { chosen.robotMap }
  /// The Linux console takes what is typed.
  var consoleTakesInput: Bool { chosen.consoleInput }
  /// The panel keys the robot has, each with the key that presses it.
  var panelKeys: [PanelKey] {
    PanelKey.all.filter { key in robot.engine?.buttons.contains(key.id) ?? true }
  }
  var removableParts: [RemovablePart] { robot.engine?.removable ?? [] }
  /// The STM32 alone, driven one command at a time.
  var isBench: Bool { chosen.bench }
  var localMCU: Bool { chosen.localMcu }
  var mcuFile: String? { chosen.mcuFile }
  var modelName: String { robot.value }
}
