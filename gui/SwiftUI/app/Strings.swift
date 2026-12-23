// SPDX-License-Identifier: Apache-2.0
import Foundation

/// User-visible strings that more than one file shows. Strings used by a
/// single file live in a private namespace at the top of that file. All of
/// them go through `String(localized:)`, so a string catalog can be added
/// later without touching the views.
enum Strings {
  static let appName = "SweeperSim"
  static let robotName = String(localized: "Roborock S50")
  static let simulation = String(localized: "Simulation")
  static let mcuFocus = String(localized: "MCU Focus")
  static let mechanics = String(localized: "Mechanics")
  static let physics = String(localized: "Physics")
  static let noSignal = String(localized: "no signal")
  static let notModelled = String(localized: "not modelled")
  static let notSimulated = String(localized: "Not simulated")
  static let mcu = String(localized: "MCU")
  static let linux = String(localized: "Linux")
  static let rapier = String(localized: "Rapier")
  static let chooseRobot = String(localized: "Choose robot")
  static let sessionSettings = String(localized: "Session settings")

  /// The analyzer's and the status bar's name for the two domains.
  static let linuxGroup = String(localized: "LINUX · R16")
  static let mcuGroup = String(localized: "MCU · STM32")

  // Commands (toolbar, menu, tooltips).
  static let run = String(localized: "Run")
  static let pause = String(localized: "Pause")
  static let resume = String(localized: "Resume")
  static let stop = String(localized: "Stop")
  static let step = String(localized: "Step")
  static let step1Instruction = String(localized: "Step 1 instruction")
  static let reset = String(localized: "Reset")
  static let speed = String(localized: "Speed")

  /// "Exploration V6 · running": the run's phase in lower case after the scene name.
  static func sceneStatus(_ scene: String?, _ phase: String) -> String {
    guard let scene, !scene.isEmpty else { return String(localized: "Exploration · \(phase.lowercased())") }
    return String(localized: "Exploration \(scene) · \(phase.lowercased())")
  }

  // The scene menu (File) and the scene states.
  static let openScene = String(localized: "Open Scene…")
  static let sceneMenu = String(localized: "Scene")
}
