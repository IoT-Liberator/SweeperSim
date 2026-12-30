// SPDX-License-Identifier: Apache-2.0

/// The screens of the window, in the order the picker shows them.
enum RobotScreen: String, CaseIterable, Identifiable {
  case simulation, mcuFocus, model, physics
  var id: String { rawValue }
  var title: String {
    switch self {
    case .simulation: L.screenSimulation
    case .mcuFocus: L.screenMcuFocus
    case .model: L.screenModel3d
    case .physics: L.screenPhysics
    }
  }

  /// The screens a session offers: MCU Focus only where it has something to show.
  static func offered(mcuViews: Bool) -> [RobotScreen] {
    allCases.filter { $0 != .mcuFocus || mcuViews }
  }

  /// The command that goes to this screen, whichever screens are offered.
  var command: AppCommand {
    switch self {
    case .simulation: AppCommand.simulation
    case .mcuFocus: AppCommand.mcuFocus
    case .model: AppCommand.model
    case .physics: AppCommand.physics
    }
  }

  /// The joint positions stand in the robot's column beside these screens.
  var showsJoints: Bool { self == .model || self == .physics }
}
