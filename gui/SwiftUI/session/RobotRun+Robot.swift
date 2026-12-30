// SPDX-License-Identifier: Apache-2.0
import Foundation

private struct NamesAsk: Encodable {
  let board: [String: String]
  let lidar: Bool
}

/// What the chosen robot and processors have, for the views to offer.
extension RobotRun {
  var hasBoard: Bool { !setup.usesFirmware }
  var hasLinux: Bool { hasBoard && setup.effectiveAP == .emulated }
  /// The description gives the robot a processor of its own that drives, with its
  /// console, clock and diagram, whatever runs it. A view of something the robot
  /// does not have is not shown.
  var motorController: Bool { robot.motion != nil }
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
  var hasAnalyzer: Bool { hasBoard && motorController }
  private var linuxForm: RobotCatalog.Form? { hasLinux ? setup.linuxOption.form : nil }
  /// The run tells the robot's own map.
  var tellsMap: Bool {
    setup.usesFirmware ? robot.engine?.libraryRobotMap == true : linuxForm?.robotMap == true
  }
  /// The Linux console takes what is typed.
  var consoleTakesInput: Bool { hasBoard && (setup.effectiveAP == .library || linuxForm?.consoleInput == true) }
  /// The panel keys the robot has, each with the key that presses it.
  var panelKeys: [PanelKey] {
    PanelKey.all.filter { key in robot.engine?.buttons.contains(key.id) ?? true }
  }
  var removableParts: [RemovablePart] { robot.engine?.removable ?? [] }
  /// The STM32 alone, driven one command at a time.
  var isBench: Bool { setup.isBench }
  var localMCU: Bool { hasBoard && setup.effectiveMCU == .library }
  var mcuFile: String? {
    let file: SetupFile = !hasBoard && setup.usesWholeRobot ? .robotLibrary : localMCU || !hasBoard ? .mcuLibrary : .mcuImage
    return setup.file(file, bundled)?.lastPathComponent
  }
  var modelName: String { robot.value }
}
