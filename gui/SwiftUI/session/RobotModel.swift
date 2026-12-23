// SPDX-License-Identifier: Apache-2.0
import Combine
import SwiftUI

enum RobotScreen: String, CaseIterable, Identifiable {
  case simulation, mcuFocus, mechanics
  var id: String { rawValue }
  var title: String {
    switch self {
    case .simulation: Strings.simulation
    case .mcuFocus: Strings.mcuFocus
    case .mechanics: Strings.mechanics
    }
  }
}

/// The peripherals the MCU Focus list offers.
enum McuPeripheral: String, CaseIterable, Identifiable {
  case usart1, usart2, spi2, timers, gpio
  var id: String { rawValue }
  var title: String {
    switch self {
    case .usart1: "USART1"
    case .usart2: "USART2 · DMA"
    case .spi2: "SPI2 · IMU"
    case .timers: "TIM2 · TIM3"
    case .gpio: "EXTI · GPIO"
    }
  }
}

enum AnalyzerTab: String, CaseIterable, Identifiable {
  case logic, bytes, physics
  var id: String { rawValue }
}

/// What the logic analyzer shows. It lives next to the window, not in the
/// view, so that switching screens does not reset it.
@MainActor final class AnalyzerState: ObservableObject {
  @Published var tab = AnalyzerTab.logic
  /// The width of the time window, in MCU ticks (72 MHz).
  @Published var span: UInt64 = 20 * ticksPerMS
  /// The end of the visible window; nil follows the latest transfer.
  @Published var cursor: UInt64?
  @Published var showMCU = true
  @Published var showLinux = true
  /// The selected channel (`analyzer-channels.json` id); the Bytes tab lists it.
  @Published var selected: String?
}

/// Everything the window remembers apart from the run itself.
@MainActor final class RobotUI: ObservableObject {
  let run: LinuxRun
  /// The scenes the app offers and the one in use.
  let scenes: SceneLibrary

  @Published var screen = RobotScreen.simulation
  @Published var inspectorShown = true
  @Published var showSettings = false
  /// What the Step control advances the MCU bench by, in 72 MHz ticks.
  @Published var benchStepTicks: UInt64 = 1
  private var starting: Task<Void, Never>?
  /// Set by the dock while the analyzer is on screen.
  @Published var analyzerVisible = false
  @Published var showTrail = true
  @Published var showMainBrush = false
  @Published var showSideBrush = false
  @Published var showLidar = true
  /// The robot's own map laid over the house (off: the scene shows reality).
  @Published var showRobotMap = false
  @Published var mapInsetExpanded = true
  @Published var selectedPeripheral = McuPeripheral.usart2
  @Published var dockHeight: Double {
    didSet { UserDefaults.standard.set(dockHeight, forKey: Self.dockHeightKey) }
  }
  @Published private(set) var plan: FloorPlan?
  @Published private(set) var planProblem: String?
  private var sceneWatch: AnyCancellable?

  private let panel: Result<RobotPanel, Error>
  var panelButtons: [RobotPanel.PhysicalButton] { (try? panel.get().physicalButtons) ?? [] }
  /// The drawn figures of the chosen robot.
  var geometry: Result<RobotGeometry, Error> { RobotCatalog.geometry(of: run.modelName) }
  var brushControls: BrushControls? { run.brushes.controls }
  let channelList: Result<AnalyzerChannelList, Error>
  let lens = SceneCamera()
  let analyzer = AnalyzerState()

  static let defaultDockHeight = 282.0
  private static let dockHeightKey = "dockHeight"

  /// `scenes` defaults to the app's list (`SceneLibrary.shared`).
  init(run: LinuxRun? = nil, scenes: SceneLibrary? = nil) {
    let run = run ?? LinuxRun()
    let scenes = scenes ?? .shared
    self.run = run
    self.scenes = scenes
    panel = SpecData.load("robot-s50")
    run.brushes.controls = run.modelURL.flatMap { try? BrushControls(url: $0) }
    channelList = SpecData.load("analyzer-channels")
    let stored = UserDefaults.standard.double(forKey: Self.dockHeightKey)
    dockHeight = stored > 0 ? stored : Self.defaultDockHeight
    // The scene opens from above and does not chase the robot until asked.
    lens.overhead = true
    lens.follow = false
    sceneWatch = scenes.$current.dropFirst().removeDuplicates().sink { [weak self] _ in
      // Published before it is set: load once the new scene is in place.
      Task { @MainActor in self?.loadPlan() }
    }
  }

  /// Read the scene in use, unless it is the one shown. Its mesh's display
  /// file is decoded off the main thread.
  func loadPlan() {
    guard let url = scenes.current else {
      plan = nil
      planProblem = String(localized: "No scene is configured. Choose a scene file with Open Scene….")
      return
    }
    guard plan?.source != url else { return }
    run.brushes.clear()
    plan = nil
    planProblem = nil
    Task {
      do {
        let loaded = try await Task.detached { try FloorPlan.read(from: url) }.value
        guard scenes.current == url else { return }
        run.brushes.fit(loaded)
        plan = loaded
      } catch {
        guard scenes.current == url else { return }
        planProblem = error.localizedDescription
      }
    }
  }

  /// A scene can be changed while no robot run uses one.
  var canChangeScene: Bool { !run.running }

  // MARK: Commands

  /// Run, Pause and Resume are one control: what it does depends on the run.
  func togglePause() {
    if run.running {
      run.togglePause()
    } else {
      startRun()
    }
  }

  private func startRun() {
    run.profile = .explore
    run.continuous = true
    run.start()
    // The bench has nothing else to show than the MCU.
    if run.isBench && run.running { screen = .mcuFocus }
  }

  func stepBench() { run.stepBench(benchStepTicks) }
  var canStepBench: Bool { run.isBench && run.running && run.paused && !run.benchBusy }
  /// Reset is a cold start of the bench; a robot run has none.
  var canResetBench: Bool { run.isBench && (run.running || run.bench != nil) }

  /// The session screen's "Start session": end what runs, then start anew with
  /// these choices and, if one was picked, this scene.
  func startSession(_ setup: SessionSetup, scene: URL?) {
    starting?.cancel()
    starting = Task {
      run.stop()
      while run.running {
        do { try await Task.sleep(nanoseconds: 20_000_000) } catch { return }
      }
      if let scene { scenes.open(scene) }
      run.apply(setup)
      startRun()
    }
  }
  func stop() { run.stop() }

  var pauseTitle: String {
    // A bench waits at reset: it has not run yet, so nothing resumes.
    if !run.running || (run.paused && run.isBench && run.bench?.ticks == 0) { return Strings.run }
    return run.paused ? Strings.resume : Strings.pause
  }
  var pauseSymbol: String { run.running && !run.paused ? "pause.fill" : "play.fill" }

  /// The step sizes of the MCU bench, in 72 MHz ticks.
  static let benchSteps: [(ticks: UInt64, title: String)] = [
    (1, String(localized: "1 instruction")), (72, "1 µs"), (7_200, "100 µs"),
    (72_000, "1 ms"), (720_000, "10 ms"), (14_400_000, "200 ms"),
  ]
  static let benchSpeeds = [0.25, 0.5, 1, 2, 4.0]

  /// The names of the commands the engine cannot carry out for a robot run yet.
  static let stepUnavailable = String(
    localized: "Stepping is not available for a robot run yet: the engine has no single-step command.")
  static let resetUnavailable = String(
    localized: "Reset is not available for a robot run yet: the engine has no reset command. Stop and run again instead.")
  static let speedUnavailable = String(
    localized: "Only 1× is available: the engine has no speed control yet.")
}

/// Plain-text rendering of values the run reports as strings.
extension LinuxRun {
  /// Simulated seconds, from the CORE counters.
  var virtualSeconds: Double? { counters["virtual"].flatMap(Double.init) }
}
