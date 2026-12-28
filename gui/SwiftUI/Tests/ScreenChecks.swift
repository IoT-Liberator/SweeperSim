// SPDX-License-Identifier: Apache-2.0

/// The screens a session offers and the keys that reach them.
func checkScreens() {
  precondition(RobotScreen.offered(mcuViews: false) == [.simulation, .model, .physics])
  precondition(RobotScreen.offered(mcuViews: true) == [.simulation, .mcuFocus, .model, .physics])
  // A screen keeps its key when MCU Focus is not offered.
  precondition(RobotScreen.allCases.map(\.shortcut) == ["1", "2", "3", "4"])
  precondition(RobotScreen.allCases.filter(\.showsJoints) == [.model, .physics])
  print("SCREENS_OK offered, keys, joints")
}
