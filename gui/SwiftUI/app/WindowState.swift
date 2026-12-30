// SPDX-License-Identifier: Apache-2.0
import AppKit
import Combine
import SwiftUI

/// The peripherals the MCU Focus list offers, their ids those of
/// data/channels.json.
enum McuPeripheral: String, CaseIterable {
  case usart1, usart2, spi2, timers, gpio, linux
}

/// The chosen row of that list: a peripheral, or one channel of it.
struct McuSelection: Equatable {
  var peripheral: McuPeripheral
  var channel: String?
}

enum AnalyzerTab: String, CaseIterable, Identifiable {
  case logic, bytes
  var id: String { rawValue }
}

/// What the physics graphs show; kept beside the window, as the analyzer's.
@MainActor final class PhysicsViewState: ObservableObject {
  /// The width of the time window, in MCU ticks (72 MHz).
  @Published var span: UInt64 = PhysicsLayout.shared.defaultSpanMS * ticksPerMS
  /// The end of the visible window; nil follows the latest sample.
  @Published var cursor: UInt64?
}

/// How the 3D Model screen looks at which robot; kept beside the window, so that
/// a visit to another screen does not reset it.
@MainActor final class ModelViewState: ObservableObject {
  /// The robot looked at while none runs; nil is the session's own.
  @Published var preview: RobotChoice?
  @Published var camera = OrbitCamera()
  /// The brushes the preview turns, and whether slowly.
  /// They turn by themselves unless motion is to be reduced.
  @Published var spinning = NSWorkspace.shared.accessibilityDisplayShouldReduceMotion
    ? BrushDrive.off : BrushDrive(main: true, side: true)
  @Published var slow = false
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
  /// The selected channel; the Bytes tab lists it, or every channel without one.
  @Published var selected: String?
}

/// Everything the window remembers apart from the run itself.
@MainActor final class RobotUI: ObservableObject {
  let run: RobotRun
  /// The scenes the app offers and the one in use.
  let scenes: SceneLibrary

  @Published var screen = RobotScreen.simulation
  @Published var columnShown = true
  /// The page of the details window.
  @Published var detailsPage = "motors"
  @Published var showSettings = false
  /// A robot's description dropped on the window, which the session screen
  /// then offers.
  @Published var pickedRobot: RobotChoice?
  /// The remembered description that is gone, for the session screen to say.
  @Published private(set) var goneRobot: String?
  /// The app has run a simulation, ever.
  @Published private(set) var used = UserDefaults.standard.bool(forKey: FirstRun.key)
  /// Where the last session is kept; nil keeps none.
  private var lastSessionFile: URL?
  /// What the Step control advances the MCU bench by, in 72 MHz ticks.
  @Published var benchStepTicks: UInt64 = 1
  private var starting: Task<Void, Never>?
  /// A description of the user's own is being read for a session about to start.
  private var rereading = false
  /// Set by the dock while the analyzer is on screen.
  @Published var analyzerVisible = false
  @Published var showTrail = true
  @Published var showMainBrush = false
  @Published var showSideBrush = false
  @Published var showLidar = true
  /// Every lidar point of the run.
  @Published var showCloud = false {
    didSet { run.wantsCloud = showCloud }
  }
  /// The robot's own map laid over the scene (off: the scene shows reality).
  @Published var showRobotMap = false
  @Published var mapInsetExpanded = true
  /// The bumper's arc and mark on the scene.
  @Published var showContacts = true
  /// The rooms' names.
  @Published var showZones = true
  @Published var mapMode = MapMode.scene
  @Published var mcuSelection = McuSelection(peripheral: .usart2)
  /// The analyzer has a window of its own.
  @Published var analyzerDetached = false
  @Published var dockHeight: Double {
    didSet { UserDefaults.standard.set(dockHeight, forKey: Self.dockHeightKey) }
  }
  @Published private(set) var sceneFile: SceneFile?
  @Published private(set) var planProblem: String?
  private var sceneWatch: AnyCancellable?

  /// The map mode in effect: the scene in a run that tells no map.
  func mapMode(in run: RobotRun) -> MapMode { run.tellsMap && !run.isBench ? mapMode : .scene }

  /// The drawn figures of the chosen robot.
  var geometry: Result<RobotGeometry, Error> { run.geometry }
  var brushControls: BrushControls? {
    // Read anew with the robot's description.
    _ = run.geometry
    return run.brushes.controls
  }
  let lens = SceneCamera()
  let analyzer = AnalyzerState()
  let physics = PhysicsViewState()
  let modelView = ModelViewState()

  static let defaultDockHeight = 282.0
  private static let dockHeightKey = "dockHeight"

  /// `scenes` defaults to the app's list (`SceneLibrary.shared`).
  init(run: RobotRun? = nil, scenes: SceneLibrary? = nil) {
    let run = run ?? RobotRun()
    let scenes = scenes ?? .shared
    self.run = run
    self.scenes = scenes
    run.brushes.controls = (try? run.geometry.get()).map(BrushControls.init)
    let stored = UserDefaults.standard.double(forKey: Self.dockHeightKey)
    dockHeight = stored > 0 ? stored : Self.defaultDockHeight
    // The scene opens whole and does not chase the robot until asked.
    lens.follow = false
    sceneWatch = scenes.$current.dropFirst().removeDuplicates().sink { [weak self] _ in
      // Published before it is set: load once the new scene is in place.
      Task { @MainActor in self?.loadScene() }
    }
  }

  /// Read the scene in use, unless it is the one shown. Its mesh's display
  /// file is decoded off the main thread.
  func loadScene() {
    guard let url = scenes.current else {
      sceneFile = nil
      planProblem = L.errorNoScene
      return
    }
    guard sceneFile?.source != url else { return }
    run.brushes.clear()
    run.clearCloud()
    sceneFile = nil
    planProblem = nil
    Task {
      do {
        let loaded = try await Task.detached { try SceneFile.read(from: url) }.value
        guard scenes.current == url else { return }
        run.brushes.fit(loaded)
        sceneFile = loaded
      } catch {
        // A file that is gone gives way to the default: no error for that.
        await scenes.refresh?.value
        guard scenes.current == url else { return }
        planProblem = error.localizedDescription
      }
    }
  }

  /// The screen in front has a view that zooms.
  var zooms: Bool { screen == .simulation || screen == .model }

  /// Zoom the screen in front, by the steps of its buttons.
  func zoom(_ command: AppCommand) {
    switch (screen, command) {
    case (.simulation, .zoomIn): lens.zoom(by: 1.3)
    case (.simulation, .zoomOut): lens.zoom(by: 1 / 1.3)
    case (.simulation, .zoomFit): lens.showWholeScene()
    case (.model, .zoomIn): modelView.camera.scale(1.25)
    case (.model, .zoomOut): modelView.camera.scale(1 / 1.25)
    case (.model, .zoomFit): modelView.camera = OrbitCamera()
    default: break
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
    guard run.robot.file != nil else { return launchRun() }
    guard !rereading else { return }
    rereading = true
    Task {
      await run.rereadOwnRobot()
      rereading = false
      launchRun()
    }
  }

  private func launchRun() {
    run.start()
    if run.running {
      used = true
      UserDefaults.standard.set(true, forKey: FirstRun.key)
      goneRobot = nil
      if let lastSessionFile { LastSession.keep(run.setup, in: lastSessionFile) }
    }
    // The bench has nothing else to show than the MCU.
    if run.isBench && run.running { screen = .mcuFocus }
  }

  /// Offer the last session's robot and files again; nothing starts.
  func restore(_ last: LastSession?, from file: URL) {
    lastSessionFile = file
    goneRobot = last?.goneRobot
    if let setup = last?.setup(bundled: run.bundled) { run.apply(setup) }
  }

  /// A file dropped on the window or handed to the app: a scene is opened as
  /// from the menu, a robot's description is offered on the session screen.
  @discardableResult func open(_ url: URL) -> Bool {
    switch OpenedFile(url) {
    case .scene(let url):
      guard canChangeScene else { return false }
      scenes.open(url)
      screen = .simulation
    case .robot(let url):
      guard !showSettings else { return false }
      Task {
        let path = url.path
        await Task.detached { _ = try? RobotCatalog.reread(path) }.value
        pickedRobot = RobotChoice.resolve(path)
        showSettings = true
      }
    case nil: return false
    }
    return true
  }

  /// What the scene says before the app's first run.
  var firstRunHint: String? {
    FirstRun.hint(used: used, running: run.running, keys: run.isBench ? [] : run.panelKeys)
  }

  /// A step of the MCU alone by the chosen size, of a whole robot by one tick
  /// of its control.
  func step() { run.isBench ? run.stepBench(benchStepTicks) : run.stepRun() }
  var canStep: Bool {
    guard run.running, run.controls?.step == true else { return false }
    return run.isBench ? run.paused && !run.benchBusy : !run.stepping
  }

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
    if !run.running || (run.paused && run.isBench && run.bench?.ticks == 0) { return L.cmdRun }
    return run.paused ? L.cmdResume : L.cmdPause
  }
  var pauseSymbol: String { run.running && !run.paused ? "pause.fill" : "play.fill" }

  /// The step sizes of the MCU bench, in 72 MHz ticks.
  static let benchSteps: [(ticks: UInt64, title: String)] = [
    (1, L.benchOneInstruction), (72, "1 µs"), (7_200, "100 µs"),
    (72_000, "1 ms"), (720_000, "10 ms"), (14_400_000, "200 ms"),
  ]
  static let speeds = SharedData.speeds
}

