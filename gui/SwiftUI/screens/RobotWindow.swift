// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

// The main window: title, toolbar, robot column and status bar around the
// Simulation, MCU Focus, 3D Model and Physics screens.

struct RobotWindow: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  init(ui: RobotUI) {
    self.ui = ui
    self.run = ui.run
  }

  /// The analyzer records the MCU's pins only while something shows them.
  private var wantsTrace: Bool {
    ui.analyzerDetached || TraceGaps.wanted(
      focusScreen: ui.screen == .mcuFocus, simulationScreen: ui.screen == .simulation,
      analyzerShown: ui.analyzerVisible)
  }

  @Environment(\.dismissWindow) private var dismissWindow

  var body: some View {
    // Read here, so that the window is told when the run fails.
    let failure = run.failure
    let meshFault = run.meshFault
    VStack(spacing: 0) {
      ZStack {
        SimulationScreen(ui: ui, run: run)
          .opacity(ui.screen == .simulation ? 1 : 0)
          .disabled(ui.screen != .simulation)
          .accessibilityHidden(ui.screen != .simulation)
        switch ui.screen {
        case .simulation: EmptyView()
        case .mcuFocus: McuFocusScreen(ui: ui, run: run)
        case .model: ModelScreen(run: run, ui: ui, state: ui.modelView)
        case .physics: PhysicsScreen(run: run, state: ui.physics)
        }
      }
      Divider()
      StatusBar(run: run, scene: ui.sceneFile?.name)
    }
    .navigationTitle(run.robot.title)
    // Closing this window quits.
    .onDisappear { dismissWindow(id: AnalyzerWindow.id) }
    .navigationSubtitle(sceneStatus(ui.sceneFile?.name, run.phase))
    .toolbar(removing: .title)
    .toolbar { RobotToolbar(ui: ui, run: run) }
    .onChange(of: run.motorController) {
      if !run.motorController && ui.screen == .mcuFocus { ui.screen = .simulation }
    }
    .inspector(isPresented: columnBinding) {
      RobotColumn(ui: ui, run: run)
        .inspectorColumnWidth(min: 320, ideal: 440, max: 640)
    }
    // After the column, so that the minimum counts it as well:
    // the window never needs to be wider than 1100 points.
    .frame(minWidth: 1100, minHeight: 700)
    .sheet(isPresented: $ui.showSettings) { SessionSetupSheet(ui: ui, run: run, scenes: ui.scenes) }
    // The engine's reason when it refuses or ends a run (a start inside an
    // obstacle of the scene's mesh, a scene file it cannot read).
    .alert(
      L.errorRunFailed,
      isPresented: Binding(get: { failure != nil }, set: { if !$0 { run.failure = nil } })
    ) {
      Button(L.btnOk) { run.failure = nil }
    } message: {
      Text(failure ?? "")
    }
    .alert(
      L.errorModel,
      isPresented: Binding(get: { meshFault != nil }, set: { if !$0 { run.meshFault = nil } })
    ) {
      Button(L.btnOk) { run.meshFault = nil }
    } message: {
      Text(meshFault ?? "")
    }
    .onGeometryChange(for: CGFloat.self) { $0.size.width } action: { width in
      // Below this width the scene would be squeezed out: the column goes.
      if width < 560 && ui.columnShown { ui.columnShown = false }
    }
    // A menu item has one shortcut: the other keys of a zoom are these buttons'.
    .background {
      ForEach([AppCommand.zoomIn, .zoomOut, .zoomFit], id: \.self) { command in
        ForEach(Array(command.otherShortcuts.enumerated()), id: \.offset) { _, shortcut in
          Button("") { ui.zoom(command) }
            .keyboardShortcut(shortcut)
            .opacity(0)
            .accessibilityHidden(true)
        }
      }
    }
    .onAppear { ui.loadScene() }
    .onChange(of: run.running) { _, started in
      guard started else { return }
      ui.modelView.preview = nil
      ui.analyzer.cursor = nil
      ui.physics.cursor = nil
    }
    .onChange(of: run.robot) { ui.modelView.preview = nil }
    .onChange(of: wantsTrace, initial: true) { _, wanted in run.viewNeedsTrace = wanted }
  }

  /// The robot column belongs to every screen but MCU Focus, which has none; its
  /// open state is kept for the way back.
  private var columnBinding: Binding<Bool> {
    Binding(
      get: { ui.screen != .mcuFocus && ui.columnShown },
      set: { if ui.screen != .mcuFocus { ui.columnShown = $0 } })
  }
}

// MARK: - Toolbar

struct RobotToolbar: ToolbarContent {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  /// Step's key, and why it is off where the run cannot be stepped.
  private var stepTip: String {
    let tip = L.cmdTip(action: L.cmdStep, shortcut: AppCommand.step.label)
    return run.controls?.step == false ? "\(tip)\n\(L.runNoStep)" : tip
  }

  var body: some ToolbarContent {
    ToolbarItem(placement: .navigation) {
      // The standard title is removed. The visible title opens the session screen.
      Button {
        ui.showSettings = true
      } label: {
        VStack(alignment: .leading, spacing: 0) {
          Text(run.robot.title).font(.headline)
          Text(sceneStatus(ui.sceneFile?.name, run.phase)).font(.caption).foregroundStyle(.secondary)
        }
      }
      .buttonStyle(.borderless)
      .help(L.settingsTitle)
      .accessibilityLabel(Text("\(L.robotTitle) · \(run.robot.title)"))
      .accessibilityHint(Text(L.settingsTitle))
    }
    .sharedBackgroundVisibility(.hidden)

    ToolbarItemGroup(placement: .navigation) {
      Button(action: ui.togglePause) {
        Label(ui.pauseTitle, systemImage: ui.pauseSymbol)
      }
      .help(L.cmdRunPauseTip(shortcut: AppCommand.runPause.label))
      Button(action: ui.stop) {
        Label(L.cmdStop, systemImage: "stop.fill")
      }
      .disabled(!run.running).help(L.cmdTip(action: L.cmdStop, shortcut: AppCommand.stop.label))
      if run.isBench {
        Menu {
          BenchStepMenuItems(ui: ui)
        } label: {
          Label(L.cmdStep, systemImage: "forward.frame.fill")
        } primaryAction: {
          ui.step()
        }
        .disabled(!ui.canStep).help(L.benchStepTip(shortcut: AppCommand.step.label))
      } else {
        Button(action: ui.step) {
          Label(L.cmdStep, systemImage: "forward.frame.fill")
        }
        .disabled(!ui.canStep).help(stepTip)
      }
      Button(action: run.reset) {
        Label(L.cmdReset, systemImage: "arrow.counterclockwise")
      }
      .disabled(!run.canReset).help(L.cmdTip(action: L.cmdReset, shortcut: AppCommand.reset.label))
      Menu {
        SpeedMenuItems(run: run)
      } label: {
        Text(speedTitle(run.askedSpeed))
      }
      .menuIndicator(.visible)
      .help(run.controls?.pace == false ? "\(L.cmdSpeed)\n\(L.runFixedSpeed)" : L.cmdSpeed)
      .accessibilityLabel(Text(L.cmdSpeed))
    }
    .sharedBackgroundVisibility(.hidden)

    ToolbarItem(placement: .principal) {
      let screens = RobotScreen.offered(mcuViews: run.motorController)
      Picker("", selection: $ui.screen) {
        ForEach(screens) { screen in
          Text(screen.title).tag(screen)
        }
      }
      .pickerStyle(.segmented).labelsHidden()
      // As wide as its segments, and no wider.
      .fixedSize()
      .help(screenTip(screens))
      .accessibilityLabel(Text(L.screenPicker))
    }

    ToolbarItemGroup(placement: .primaryAction) {
      SyncChip(run: run)
      Button {
        ui.columnShown.toggle()
      } label: {
        Label(L.inspectorShort, systemImage: "sidebar.trailing")
      }
      .disabled(ui.screen == .mcuFocus).help(L.cmdTip(action: L.inspectorToggle, shortcut: AppCommand.robotColumn.label))
    }
    .sharedBackgroundVisibility(.hidden)
  }
}

private func speedTitle(_ speed: Double) -> String { String(format: "%g×", speed) }

private func screenTip(_ screens: [RobotScreen]) -> String {
  screens.map { L.cmdTip(action: $0.title, shortcut: $0.command.label) }.joined(separator: ", ")
}

/// The scene and the run's phase in lower case; the phase alone without a scene.
private func sceneStatus(_ scene: String?, _ phase: String) -> String {
  guard let scene, !scene.isEmpty else { return phase }
  return L.statusScene(scene: scene, phase: phase.lowercased())
}

/// Speed choices. A run that goes in real time only lists them unavailable,
/// with the reason as a disabled line.
struct SpeedMenuItems: View {
  @Bindable var run: RobotRun

  var body: some View {
    let fixed = run.controls?.pace == false
    Picker(L.cmdSpeed, selection: fixed ? .constant(1.0) : $run.speed) {
      ForEach(RobotUI.speeds, id: \.self) { Text(speedTitle($0)).tag($0) }
    }
    .pickerStyle(.inline).labelsHidden()
    .disabled(fixed)
    if fixed {
      Divider()
      Text(L.runFixedSpeed)
    }
  }
}

struct BenchStepMenuItems: View {
  @ObservedObject var ui: RobotUI

  var body: some View {
    Picker(L.benchStepSize, selection: $ui.benchStepTicks) {
      ForEach(RobotUI.benchSteps, id: \.ticks) { Text($0.title).tag($0.ticks) }
    }
    .pickerStyle(.inline)
  }
}

// MARK: - Synchronisation chip

/// The two processors with a check mark or a warning, the real-time factor and
/// the offset. Only one gap exists in the engine's output, so MCU and Linux
/// share one verdict. The marks say "out of sync" without the words, for which
/// the narrowest toolbar has no room.
struct SyncChip: View {
  let run: RobotRun

  private enum Verdict { case idle, unknown, ok, lagging }
  private var verdict: Verdict {
    guard run.running else { return .idle }
    guard let lagging = run.syncLagging else { return .unknown }
    return lagging ? .lagging : .ok
  }

  private func element(_ name: String, _ verdict: Verdict?) -> some View {
    let symbol: String
    switch verdict {
    case .ok: symbol = "checkmark"
    case .lagging: symbol = "exclamationmark.triangle.fill"
    default: symbol = "minus"
    }
    return HStack(spacing: 3) {
      Image(systemName: symbol).font(.caption2.weight(.bold))
        .foregroundStyle(verdict == .ok ? Theme.ok : verdict == .lagging ? Theme.danger : .secondary)
      Text(name).foregroundStyle(verdict == nil ? Color.secondary : Color.primary)
    }
  }

  var body: some View {
    if run.isBench {
      // The MCU alone: nothing to be in step with.
      HStack(spacing: 8) {
        element(L.termMcu, run.running ? .ok : .idle)
        element(L.termLinuxCpu, nil)
        Text(L.statusNotSimulated).foregroundStyle(.secondary)
        if run.running, let speed = run.shownSpeed {
          Text(String(format: "%.2f×", speed)).monospacedDigit().bold()
        }
      }
      .font(.caption).lineLimit(1).fixedSize()
      .padding(.horizontal, 6)
      .accessibilityElement(children: .ignore)
      .accessibilityLabel(Text(L.mcuNotSimulatedCpu))
    } else if run.motorController {
      robotRun
    } else {
      // One processor: there is nothing to be in step with.
      if run.running, let speed = run.shownSpeed {
        Text(String(format: "%.2f×", speed)).font(.caption).monospacedDigit().bold().padding(.horizontal, 6)
      }
    }
  }

  private var robotRun: some View {
    HStack(spacing: 8) {
      // A firmware library is both processors in one, with nothing to compare.
      if verdict == .ok || verdict == .lagging {
        element(L.termMcu, verdict)
        element(L.termLinuxCpu, verdict)
      }
      if run.running {
        if let speed = run.shownSpeed {
          Text(String(format: "%.2f×", speed)).monospacedDigit().bold()
        } else {
          Text(L.sensorValueNoSignal).foregroundStyle(.secondary)
        }
        if let gap = run.syncGapMs {
          Text(String(format: "Δ %.3f ms", gap)).monospacedDigit().foregroundStyle(.secondary)
        }
      }
    }
    .font(.caption).lineLimit(1).fixedSize()
    .padding(.horizontal, 6)
    .accessibilityElement(children: .combine)
    .accessibilityLabel(Text(accessibilitySummary))
    .accessibilityAddTraits(.updatesFrequently)
    .help(L.statusSyncHelp)
    .onChange(of: verdict) { _, now in
      if now == .lagging {
        AccessibilityNotification.Announcement(L.statusSyncSimulationOutOfSync).post()
      }
    }
  }

  private var accessibilitySummary: String {
    let state: String
    switch verdict {
    case .idle: state = L.statusSyncNotRunning
    case .unknown: state = L.sensorValueNoSignal
    case .ok: state = L.statusSyncInSync
    case .lagging: state = L.statusSyncOutOfSync
    }
    return L.statusSyncSummary(state: state)
  }
}

// MARK: - Status bar

/// The run's time in the motion processor's ticks; a view of its own, which the
/// live samples redraw.
private struct RunTick: View {
  let run: RobotRun
  @ObservedObject var live: RobotLive

  var body: some View {
    if let ticks = run.mcuOutputs(live.latest).ticks { Text(String(ticks)).monospacedDigit() } else { NoSignal() }
  }
}

struct StatusBar: View {
  let run: RobotRun
  /// The scene in use.
  var scene: String?

  private var phaseSymbol: String {
    if !run.running { return "stop.circle" }
    return run.paused ? "pause.circle" : "play.circle"
  }

  var body: some View {
    HStack(spacing: 10) {
      Label(run.phase, systemImage: phaseSymbol).labelStyle(.titleAndIcon)
      Divider().frame(height: 12)
      HStack(spacing: 4) {
        Text("T+")
        if let t = run.virtualSeconds { Text(formatClock(t)).monospacedDigit() } else { NoSignal() }
      }
      if run.motorController {
        Divider().frame(height: 12)
        HStack(spacing: 4) {
          Text(L.mcuTick)
          RunTick(run: run, live: run.robotLive)
        }
      }
      Spacer()
      if run.motorController, let clock = run.board["clock"] {
        Text(L.statusModelledTime(clock: clock))
        Divider().frame(height: 12)
      }
      Text(scene ?? L.statusNoScene)
    }
    .font(.callout).foregroundStyle(.secondary)
    .padding(.horizontal, 12).frame(height: 26)
    .background(.bar)
    .accessibilityElement(children: .combine)
  }
}
