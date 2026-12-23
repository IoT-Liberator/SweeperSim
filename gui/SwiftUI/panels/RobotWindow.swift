// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

// SweeperSim main window: the shell (title, toolbar, inspector, status bar) and
// the Simulation, MCU Focus and Mechanics screens.
//
// DATA GAPS and delivered channels. The inspector uses "no signal" without
// a run or reading and "not modelled" for an absent input during a run.
// Unavailable controls are disabled with a tooltip. The remaining proposals
// follow the existing POSE, CORE and MCU_EVENTS output formats.
//
//  1. Commands: `step <ticks>`, `reset`, `speed <factor>` on the control
//     channel. Until then Step and Reset are disabled and the speed menu
//     offers 1× only.
//  2. MCU clock: `tick=<u64>` (72 MHz) in the CORE line, for the status bar and
//     the MCU Focus chip.
//  3. (Delivered.) Robot sensors and actuators via sweepersim_native_robot_live_v1,
//     sampled at 30 Hz by the inspector. Dock IR requires an equipped scene
//     and robot. SIL has digital cliff bits and no wall input. Gaps are
//     labelled "not modelled" when the corresponding model is absent.
//  4. Contacts: `CONTACT t=<s> x=<m> y=<m> side=<front-left|…>` per event, for
//     the scene marker, its label and the analyzer marker. Cleaned zones:
//     `ZONE id=<n> state=<cleaning|done> poly=<x,y;…>` or a cell mask.
//  5. (Delivered.) Linux-domain analyzer channels: `LINUX_EVENTS
//     [[tick,channel,a,b],…]` after `trace on`, on the MCU's tick clock:
//     10 UART0 TX byte, 11 UART0 RX byte, 12 scanner UART burst (`a` first
//     byte, `b` count).
//  6. (Delivered.) The buttons channel (A·B·C): the existing `MCU_EVENTS`
//     channel 8, the button mask as a level change.
//  8. Rapier and per-element synchronisation: today only one `sync_gap_us`
//     exists. Wanted: `SYNC rapier=<ok|lag> mcu=<ok|lag> linux=<ok|lag>
//     gap_us=<n>`; and a physics state (scene name, step count).
//  9. MCU registers (PC, SP, LR, xPSR, IPSR, PRIMASK, VTOR), TIM2/TIM3 and
//     EXTI/GPIO counters, and USART2 protocol facts (version response, TLV
//     count, last request) from the MCU that runs with Linux. The MCU bench
//     answers with all of them (`LinuxRun.bench`); a robot run does not.
//
// Item 7, the robot's own map (SLAM), is delivered: the board prints the OEM
// application's grid, believed pose and path every 2 s of virtual time as
// `ROBOT_MAP_STATUS/GRID/POSE/PATH` lines (`RobotMap` in
// crates/sim-core/src/allwinner_r16/map_publish.rs, asked for with the `robot-map` command);
// `RobotMapModel` in LinuxPanel.swift reads them. RobotMapLayer.swift draws
// them in the scene and RobotMapView.swift draws the inset and comparison.

struct RobotWindow: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun
  @ObservedObject var analyzer: AnalyzerState

  init(ui: RobotUI) {
    self.ui = ui
    self.run = ui.run
    self.analyzer = ui.analyzer
  }

  /// The analyzer records the MCU's pins only while something shows them.
  private var wantsTrace: Bool {
    TraceGaps.wanted(
      focusScreen: ui.screen == .mcuFocus, simulationScreen: ui.screen == .simulation,
      analyzerShown: ui.analyzerVisible, physicsTab: analyzer.tab == .physics)
  }

  var body: some View {
    VStack(spacing: 0) {
      ZStack {
        SimulationScreen(ui: ui, run: run)
          .opacity(ui.screen == .simulation ? 1 : 0)
          .disabled(ui.screen != .simulation)
          .accessibilityHidden(ui.screen != .simulation)
        if ui.screen == .mcuFocus {
          McuFocusScreen(ui: ui, run: run)
        } else if ui.screen == .mechanics {
          MechanicsScreen(run: run)
        }
      }
      Divider()
      StatusBar(run: run, scene: ui.plan?.name)
    }
    .navigationTitle(run.robot.title)
    .navigationSubtitle(Strings.sceneStatus(ui.plan?.name, run.phase))
    .toolbar(removing: .title)
    .toolbar { RobotToolbar(ui: ui, run: run) }
    .onChange(of: run.hasBoard) {
      if !run.hasBoard && ui.screen == .mcuFocus { ui.screen = .simulation }
    }
    .inspector(isPresented: inspectorBinding) {
      InspectorColumn(ui: ui, run: run)
        .inspectorColumnWidth(min: 320, ideal: 440, max: 640)
    }
    // After the inspector, so that the minimum counts the inspector as well:
    // the window never needs to be wider than 1100 points.
    .frame(minWidth: 1100, minHeight: 700)
    .sheet(isPresented: $ui.showSettings) { SessionSetupSheet(ui: ui, run: run, scenes: ui.scenes) }
    // The engine's reason when it refuses or ends a run (a start inside an
    // obstacle of the scene's mesh, a scene file it cannot read).
    .alert(
      L.runFailed,
      isPresented: Binding(get: { run.failure != nil }, set: { if !$0 { run.failure = nil } })
    ) {
      Button(L.ok) { run.failure = nil }
    } message: {
      Text(run.failure ?? "")
    }
    .onGeometryChange(for: CGFloat.self) { $0.size.width } action: { width in
      // Below this width the scene would be squeezed out: the inspector goes.
      if width < 560 && ui.inspectorShown { ui.inspectorShown = false }
    }
    .onAppear { ui.loadPlan() }
    .onChange(of: run.running) { _, started in if started { ui.analyzer.cursor = nil } }
    .onChange(of: wantsTrace, initial: true) { _, wanted in run.viewNeedsTrace = wanted }
  }

  /// The inspector belongs to the Simulation screen; its open state is kept
  /// for the way back.
  private var inspectorBinding: Binding<Bool> {
    Binding(
      get: { ui.screen == .simulation && ui.inspectorShown },
      set: { if ui.screen == .simulation { ui.inspectorShown = $0 } })
  }
}

private enum L {
  static let robot = String(localized: "Robot")
  static let runFailed = String(localized: "The simulation stopped")
  static let ok = String(localized: "OK")
}

// MARK: - Toolbar

struct RobotToolbar: ToolbarContent {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  private enum T {
    static let pauseTip = String(localized: "Pause or resume the simulation (Space)")
    static let runTip = String(localized: "Run the simulation (Space)")
    static let stopTip = String(localized: "Stop the simulation (⌘.)")
    static let stepTip = String(localized: "Step 1 instruction (⌘→)")
    static let resetTip = String(localized: "Reset (⌘R)")
    static let benchStepTip = String(localized: "Step the MCU (⌘→); hold to choose the step size")
    static let speedTip = String(localized: "Speed")
    static let inspectorTip = String(localized: "Show or hide the inspector (⌥⌘0)")
    static let inspector = String(localized: "Inspector")
  }

  var body: some ToolbarContent {
    ToolbarItem(placement: .navigation) {
      // The standard title is removed. The visible title opens the session screen.
      Button {
        ui.showSettings = true
      } label: {
        VStack(alignment: .leading, spacing: 0) {
          Text(run.robot.title).font(.headline)
          Text(Strings.sceneStatus(ui.plan?.name, run.phase)).font(.caption).foregroundStyle(.secondary)
        }
      }
      .buttonStyle(.borderless)
      .help(Strings.sessionSettings)
      .accessibilityLabel(Text("\(L.robot) · \(run.robot.title)"))
      .accessibilityHint(Text(Strings.sessionSettings))
    }
    .sharedBackgroundVisibility(.hidden)

    ToolbarItemGroup(placement: .navigation) {
      Button(action: ui.togglePause) {
        Label(ui.pauseTitle, systemImage: ui.pauseSymbol)
      }
      .help(run.running ? "\(ui.pauseTitle) · \(T.pauseTip)" : T.runTip)
      Button(action: ui.stop) {
        Label(Strings.stop, systemImage: "stop.fill")
      }
      .disabled(!run.running).help(T.stopTip)
      if run.isBench {
        Menu {
          BenchStepMenuItems(ui: ui)
        } label: {
          Label(Strings.step1Instruction, systemImage: "forward.frame.fill")
        } primaryAction: {
          ui.stepBench()
        }
        .disabled(!ui.canStepBench).help(T.benchStepTip)
        Button(action: run.resetBench) {
          Label(Strings.reset, systemImage: "arrow.counterclockwise")
        }
        .disabled(!ui.canResetBench).help(T.resetTip)
      } else {
        Button {
        } label: {
          Label(Strings.step1Instruction, systemImage: "forward.frame.fill")
        }
        .disabled(true).help("\(T.stepTip)\n\(RobotUI.stepUnavailable)")
        Button {
        } label: {
          Label(Strings.reset, systemImage: "arrow.counterclockwise")
        }
        .disabled(true).help("\(T.resetTip)\n\(RobotUI.resetUnavailable)")
      }
      Menu {
        SpeedMenuItems(run: run)
      } label: {
        Text(run.isBench ? speedTitle(run.benchSpeed) : "1×")
      }
      .menuIndicator(.visible)
      .help(run.isBench ? T.speedTip : "\(T.speedTip)\n\(RobotUI.speedUnavailable)")
      .accessibilityLabel(Text(Strings.speed))
    }
    .sharedBackgroundVisibility(.hidden)

    ToolbarItem(placement: .principal) {
      Picker("", selection: $ui.screen) {
        ForEach(RobotScreen.allCases.filter { $0 != .mcuFocus || run.hasBoard }) { screen in
          Text(screen.title).tag(screen)
        }
      }
      .pickerStyle(.segmented).labelsHidden()
      .frame(width: 316)
      .help(String(localized: "Simulation (⌘1), MCU Focus (⌘2), Mechanics (⌘3)"))
      .accessibilityLabel(Text("Screen"))
    }

    ToolbarItemGroup(placement: .primaryAction) {
      SyncChip(run: run)
      Button {
        ui.inspectorShown.toggle()
      } label: {
        Label(T.inspector, systemImage: "sidebar.trailing")
      }
      .disabled(ui.screen != .simulation).help(T.inspectorTip)
    }
    .sharedBackgroundVisibility(.hidden)
  }
}

private func speedTitle(_ speed: Double) -> String { String(format: "%g×", speed) }

/// Speed choices. A robot run goes in real time only, so the rest are listed
/// but unavailable, with the reason as a disabled line. The bench takes any.
struct SpeedMenuItems: View {
  @ObservedObject var run: LinuxRun

  var body: some View {
    if run.isBench {
      Picker(Strings.speed, selection: $run.benchSpeed) {
        ForEach(RobotUI.benchSpeeds, id: \.self) { Text(speedTitle($0)).tag($0) }
      }
      .pickerStyle(.inline).labelsHidden()
    } else {
      Toggle("1×", isOn: .constant(true))
      Toggle("0.5×", isOn: .constant(false)).disabled(true)
      Toggle("2×", isOn: .constant(false)).disabled(true)
      Toggle(String(localized: "Maximum"), isOn: .constant(false)).disabled(true)
      Divider()
      Text(RobotUI.speedUnavailable)
    }
  }
}

struct BenchStepMenuItems: View {
  @ObservedObject var ui: RobotUI

  var body: some View {
    Picker(String(localized: "Step size"), selection: $ui.benchStepTicks) {
      ForEach(RobotUI.benchSteps, id: \.ticks) { Text($0.title).tag($0.ticks) }
    }
    .pickerStyle(.inline)
  }
}

// MARK: - Synchronisation chip

/// Rapier / MCU / Linux with a check mark or a warning, the real-time factor
/// and the offset. Only one gap exists in the engine's output, so MCU and
/// Linux share one verdict and Rapier has no signal.
struct SyncChip: View {
  @ObservedObject var run: LinuxRun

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
        element(Strings.mcu, run.running ? .ok : .idle)
        element(Strings.linux, nil)
        Text(Strings.notSimulated).foregroundStyle(.secondary)
        if run.running, let speed = run.effectiveSpeed {
          Text(String(format: "%.2f×", speed)).monospacedDigit().bold()
        }
      }
      .font(.caption).lineLimit(1).fixedSize()
      .padding(.horizontal, 6)
      .accessibilityElement(children: .ignore)
      .accessibilityLabel(Text(String(localized: "STM32 bench. Linux is not simulated.")))
    } else {
      robotRun
    }
  }

  private var robotRun: some View {
    HStack(spacing: 8) {
      element(Strings.rapier, nil)
      element(Strings.mcu, verdict)
      element(run.hasLinux ? Strings.linux : "AP", verdict)
      if verdict == .lagging { Text(String(localized: "Out of sync")).foregroundStyle(Theme.danger) }
      if run.running {
        if let speed = run.effectiveSpeed {
          Text(String(format: "%.2f×", speed)).monospacedDigit().bold()
        } else {
          Text(Strings.noSignal).foregroundStyle(.secondary)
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
    .help(String(localized: "Synchronisation of the simulated parts. The engine reports one offset for the MCU and Linux; Rapier has no signal yet."))
    .onChange(of: verdict) { _, now in
      if now == .lagging {
        AccessibilityNotification.Announcement(String(localized: "Simulation out of sync")).post()
      }
    }
  }

  private var accessibilitySummary: String {
    let state: String
    switch verdict {
    case .idle: state = String(localized: "not running")
    case .unknown: state = Strings.noSignal
    case .ok: state = String(localized: "in sync")
    case .lagging: state = String(localized: "out of sync")
    }
    return String(localized: "Synchronisation: MCU and Linux \(state), Rapier \(Strings.noSignal)")
  }
}

// MARK: - Status bar

struct StatusBar: View {
  @ObservedObject var run: LinuxRun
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
      Divider().frame(height: 12)
      HStack(spacing: 4) {
        Text(String(localized: "Local MCU"))
        Text("· tick")
        if let ticks = run.bench?.ticks { Text(String(ticks)).monospacedDigit() } else { NoSignal() }
      }
      Spacer()
      Text(String(localized: "Modelled time · 72 MHz"))
      Divider().frame(height: 12)
      Text(scene.map { String(localized: "Scene \($0)") } ?? String(localized: "No scene"))
    }
    .font(.callout).foregroundStyle(.secondary)
    .padding(.horizontal, 12).frame(height: 26)
    .background(.bar)
    .accessibilityElement(children: .combine)
  }
}
