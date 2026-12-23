// SPDX-License-Identifier: Apache-2.0
import SwiftUI

extension Channel {
  var tint: Color {
    switch self {
    case .console: return adaptive(0x546a88, 0x9fb3cc)
    case .rx: return blue
    case .tx: return orange
    case .spi: return turquoise
    case .drdy: return violet
    case .left: return adaptive(0x3563ac, 0x7fa8f0)
    case .right: return adaptive(0x0d8872, 0x4fd6b8)
    case .keys, .bumper: return violet
    case .uart0Tx: return orange
    case .uart0Rx: return blue
    case .scanner: return turquoise
    }
  }
}

/// Light or dark with the window; the scene and the consoles are dark in both.
let palette = Palette(dark: false, followsWindow: true)
let registerNames =
  (0...12).map { "R" + String($0) } + [
    "SP", "LR", "PC", "xPSR", "PRIMASK", "CONTROL", "IPSR", "MSP", "PSP", "BASEPRI",
  ]

let peripheralNames = [
  "USART1 · SR", "USART1 · BRR", "USART1 · CR1", "USART1 · CR2", "USART1 · CR3",
  "USART2 · SR", "USART2 · BRR", "USART2 · CR1", "USART2 · CR2", "USART2 · CR3",
  "SPI2 · SR", "SPI2 · CR1", "SPI2 · CR2",
]

struct BenchScreen: View {
  @ObservedObject var s: Session
  // We observe s.linux directly so the sidebar button state reacts to run changes.
  @ObservedObject private var linuxRun: LinuxRun
  @State private var advanced = false

  init(s: Session) {
    self.s = s
    self.linuxRun = s.linux
  }
  @State private var peripheralDetails = false
  @State private var scale = 1.0
  @State private var advancedHeight: CGFloat? = nil
  @State private var exploreView = false
  @StateObject private var lens = SceneCamera()
  private var t: Palette { palette }
  private var stepNames: [(UInt64, String)] {
    [(1, "1 instr."), (72, "1 µs"), (7200, "100 µs"), (72000, "1 ms"), (720000, "10 ms")]
  }
  private var statusColor: Color {
    switch s.phase {
    case .running: return t.aqua
    case .stopped: return .red
    case .paused: return orange
    default: return t.sub
    }
  }
  @State private var benchStarted = false
  var body: some View {
    diagnosticsBody.onAppear {
      s.ensurePlan()
      // The bench's own MCU starts with the window, once.
      if !benchStarted {
        benchStarted = true
        s.reset()
      }
    }
  }

  private var diagnosticsBody: some View {
    VStack(spacing: 0) {
      header
        // The engine's reason when it refuses or ends a robot run.
        .alert(
          "The simulation stopped",
          isPresented: Binding(get: { linuxRun.failure != nil }, set: { if !$0 { linuxRun.failure = nil } })
        ) {
          Button("OK") { linuxRun.failure = nil }
        } message: {
          Text(linuxRun.failure ?? "")
        }
      Divider()
      HStack(spacing: 0) {
        if s.sidebar {
          left
          Divider()
        }
        GeometryReader { proxy in
          if exploreView, let plan = s.plan {
            // Explore mode: show V6 isometric scene with live POSE + paired consoles
            if s.linuxConsole {
              VSplitView {
                ExploreScenePane(plan: plan, run: s.linux, lens: lens)
                  .frame(minHeight: 220)
                linuxConsolePaneWithControls
                  .frame(minHeight: 160)
              }
            } else {
              ExploreScenePane(plan: plan, run: s.linux, lens: lens)
            }
          } else if s.lidarView {
            if s.linuxConsole {
              VSplitView {
                LidarPanel(s: s)
                  .frame(minHeight: 300)
                linuxConsolePaneWithControls
                  .frame(minHeight: 180)
              }
            } else {
              LidarPanel(s: s)
            }
          } else {
            VStack(spacing: 0) {
              if s.motionView { MotionPanel(s: s) } else { workspace }
              Divider()
              Analyzer(s: s).frame(
                height: advancedHeight.map { min($0, proxy.size.height * 0.68) }
                  ?? min(292, max(240, proxy.size.height * 0.345)))
              if s.linuxConsole {
                Divider()
                linuxConsolePaneWithControls
                  .frame(height: min(260, proxy.size.height * 0.30))
              }
            }
          }
        }
        if s.details {
          Divider()
          if s.lidarView { ScanInspector(s: s) } else { right }
        }
      }
      Divider()
      footer
    }.foregroundStyle(t.text).background(t.back).font(.system(size: 14))
    .ignoresSafeArea(.container, edges: .top)
    .alert(
      "Local file",
      isPresented: Binding(
        get: { s.showFileError != nil }, set: { if !$0 { s.showFileError = nil } })
    ) {
      Button("OK") { s.showFileError = nil }
    } message: {
      Text(s.showFileError ?? "")
    }
  }
  func icon(_ symbol: String, _ title: String, action: @escaping () -> Void) -> some View {
    Button(action: action) {
      Image(systemName: symbol).font(.system(size: 16, weight: .medium)).frame(
        width: 26, height: 28
      ).contentShape(Rectangle())
    }.buttonStyle(.plain).help(title).accessibilityLabel(title)
  }
  var header: some View {
    HStack(spacing: 14) {
      Color.clear.frame(width: 69, height: 1)
      icon("sidebar.left", "Sidebar") { s.sidebar.toggle() }
      Divider().frame(height: 24)
      VStack(alignment: .leading, spacing: 2) {
        Text("S50 Simulator").font(.system(size: 16, weight: .semibold))
        Text("IoT Liberator").font(.system(size: 12)).foregroundStyle(t.sub)
      }
      Spacer()
      HStack(spacing: 12) {
        icon("arrow.counterclockwise", "Reset to the startup vector") { s.reset() }
          .keyboardShortcut("r", modifiers: .command)
        Button(action: { s.toggle() }) {
          Label(
            s.running ? "Pause" : "Run", systemImage: s.running ? "pause.fill" : "play.fill"
          )
          .font(.system(size: 14, weight: .semibold)).foregroundStyle(.white).frame(
            width: 109, height: 34
          )
          .background(s.canToggle ? ink(0x0878e7) : Color.gray.opacity(0.55), in: Capsule())
        }.buttonStyle(.plain).disabled(!s.canToggle).keyboardShortcut(.space, modifiers: []).help(
          "Run or pause (Space)")
        HStack(spacing: 6) {
          Button {
            s.step()
          } label: {
            Label("Step", systemImage: "forward.end.fill").fontWeight(.medium).frame(height: 30)
          }
          .buttonStyle(.plain).disabled(!s.canStep).keyboardShortcut(
            .rightArrow, modifiers: .command
          ).help("Advance by the selected interval (⌘→)")
          Divider().frame(height: 16)
          Menu {
            ForEach(stepNames, id: \.0) { n, title in
              Button {
                s.stepSize = n
              } label: {
                Label(title, systemImage: s.stepSize == n ? "checkmark" : "")
              }
            }
          } label: {
            Text(stepNames.first { $0.0 == s.stepSize }?.1 ?? "")
          }
          .menuStyle(.borderlessButton).frame(width: 78).help("Execution step")
        }.padding(.horizontal, 12).frame(height: 34).background(t.back, in: Capsule()).overlay(
          Capsule().stroke(t.line))
      }
      Spacer()
      Menu {
        ForEach([0.1, 0.25, 0.5, 1.0, 0.0], id: \.self) { value in
          Button {
            s.rate = value
          } label: {
            Text(rateName(value))
          }
        }
      } label: {
        Text(rateName(s.rate)).fontWeight(.medium)
      }
      .menuStyle(.borderlessButton).frame(width: 64).help("Requested speed")
      icon("sidebar.right", s.lidarView ? "Inspector LiDAR" : "Register inspector") {
        s.details.toggle()
      }
    }.padding(.horizontal, 17).frame(height: 62).background(t.bar)
  }
  func rateName(_ v: Double) -> String { v == 0 ? "Max." : String(format: "%g×", v) }
  func heading(_ name: String) -> some View {
    Text(name).font(.system(size: 12, weight: .semibold)).foregroundStyle(t.sub).padding(
      .leading, 9
    ).padding(.top, 16).padding(.bottom, 5)
  }
  func row(
    _ symbol: String, _ name: String, _ selected: Bool = false, _ c: Color? = nil,
    _ amount: String? = nil, action: @escaping () -> Void
  ) -> some View {
    Button(action: action) {
      HStack(spacing: 8) {
        Image(systemName: symbol).font(.system(size: 14, weight: .medium)).foregroundStyle(
          c ?? (selected ? blue : t.sub)
        ).frame(width: 18)
        Text(name).font(.system(size: 13, weight: selected ? .semibold : .regular))
        Spacer(minLength: 0)
        if let amount {
          Text(amount).font(.system(size: 11, weight: .medium, design: .monospaced))
            .foregroundStyle(c ?? t.sub)
        }
      }.padding(.horizontal, 9).frame(height: 34).background(
        selected ? blue.opacity(0.12) : .clear, in: RoundedRectangle(cornerRadius: 8)
      ).contentShape(Rectangle())
    }.buttonStyle(.plain)
  }
  var left: some View {
    VStack(alignment: .leading, spacing: 0) {
      HStack(spacing: 10) {
        Image(systemName: "circle.hexagongrid.fill").font(.system(size: 23)).foregroundStyle(blue)
        VStack(alignment: .leading, spacing: 2) {
          Text("Roborock S50").font(.system(size: 15, weight: .semibold))
          Text("S502 · STM32F103").font(.system(size: 12)).foregroundStyle(t.sub)
        }
      }.padding(.horizontal, 9).frame(height: 61)
      Divider()
      ScrollView(.vertical, showsIndicators: true) {
        VStack(alignment: .leading, spacing: 1) {
          heading("View")
          row("cpu", "MCU bench", !s.motionView) {
            s.motionView = false
            s.lidarView = false
          }
          row("move.3d", "Motion · UART2", s.motionView && !s.lidarView) { s.openMotion() }
            .disabled(!s.canDrive)
          row("house.lodge", "House · LiDAR", s.lidarView) { s.openLidar() }.disabled(!s.canDrive)
          row(
            "desktopcomputer", "Linux · Unicorn",
            s.linuxConsole,
            linuxRun.running ? Color(red: 0.43, green: 0.91, blue: 0.72) : nil
          ) {
            s.linuxConsole.toggle()
            if s.linuxConsole { exploreView = false }
          }
          if s.linuxConsole && linuxRun.profile == .explore {
            row(
              "figure.walk", "Exploration map",
              exploreView,
              linuxRun.livePose != nil ? Color(red: 0.43, green: 0.91, blue: 0.72) : nil
            ) {
              s.ensurePlan()
              exploreView.toggle()
            }
          }
          heading("Execution")
          row("power", "Cold start") { s.reset() }
          row(
            "cable.connector", s.snapshot?.version == true ? "Request version" : "Until version",
            s.stopPoint == .version
          ) {
            s.filter = .tx
            s.pane = .scope
            s.run(until: .version)
          }.disabled(!s.canStep).help("Run until the version response has a valid CRC")
          row("gyroscope", "Until IMU read", s.stopPoint == .imu) {
            s.filter = .spi
            s.pane = .scope
            s.run(until: .imu)
          }.disabled(!s.canStep)
          if s.lidarView {
            heading("Scene")
            row("scope", "Export scan…") { s.saveScan() }.disabled(
              s.recording.scan.beams.isEmpty)
            row("waveform.path", "Logic analyzer") {
              s.openMotion()
              s.pane = .scope
            }
          } else {
            heading("Channels")
            row("waveform.path", "All channels", s.filter == nil && s.pane != .console && s.pane != .physics) {
              select(nil)
            }
            ForEach(
              s.snapshot?.motion == nil
                ? [Channel.console, .rx, .tx, .spi, .drdy]
                : [Channel.console, .rx, .tx, .spi, .drdy, .left, .right]
            ) { ch in
              row(
                "circle.fill", ch.title, s.filter == ch && s.pane != .console && s.pane != .physics, ch.tint,
                String(s.recording.count(ch))
              ) { select(ch) }
            }
            heading("Tools")
            row("terminal", "USART1 console", s.pane == .console) { s.pane = .console }
            row("number", "Hex traffic", s.pane == .bytes) { s.pane = .bytes }
            row("square.and.arrow.up", "Export CSV…") { s.save() }.disabled(
              s.recording.all.isEmpty)
          }
          heading("SRAM")
          Picker("SRAM", selection: Binding(get: { s.ram }, set: { s.reset(profile: $0) }))
          {
            Text("64 KiB").tag(64)
            Text("48 KiB").tag(48)
          }.labelsHidden().pickerStyle(.segmented).padding(.horizontal, 8).disabled(s.running).help(
            "Changing the profile restarts the board")
          if s.ram == 48 {
            Text("Negative control for the RAM self-test").font(.caption).foregroundStyle(orange)
              .padding(8)
          }
        }
      }
      Divider()
      row("folder", "Open firmware…") { s.selectFirmware() }.disabled(s.running).padding(
        .vertical, 8)
    }.padding(.horizontal, 11).frame(width: 213).background(t.side)
  }
  func select(_ ch: Channel?) {
    s.filter = ch
    if s.pane == .console || s.pane == .physics { s.pane = .scope }
    s.inspect = nil
  }
  var workspace: some View {
    VStack(spacing: 0) {
      HStack(spacing: 9) {
        Image(systemName: "cpu").foregroundStyle(blue)
        Text("MCU bench").fontWeight(.semibold)
        Image(systemName: "chevron.right").font(.caption2).foregroundStyle(t.sub)
        Text(s.firmware.lastPathComponent).foregroundStyle(t.sub).lineLimit(1).truncationMode(
          .middle
        ).help(s.firmware.path)
        Spacer(minLength: 5)
        Button {
          scale = max(0.65, scale - 0.1)
        } label: {
          Image(systemName: "minus.magnifyingglass")
        }.buttonStyle(.plain).help("Zoom out")
        Button {
          scale = 1
        } label: {
          Text("\(Int((scale*100).rounded()))%").monospacedDigit()
        }.buttonStyle(.plain).help("Reset zoom")
        Button {
          scale = min(1.7, scale + 0.1)
        } label: {
          Image(systemName: "plus.magnifyingglass")
        }.buttonStyle(.plain).help("Zoom in")
        icon(
          advancedHeight == nil
            ? "rectangle.bottomthird.inset.filled" : "rectangle.compress.vertical",
          "Expand or collapse the analyzer"
        ) { advancedHeight = advancedHeight == nil ? 530 : nil }
      }.padding(.horizontal, 15).frame(height: 43)
      Divider()
      ZStack {
        ChassisView(scale: scale, focus: s.filter?.rawValue ?? 0).equatable()
        VStack {
          HStack {
            HStack(spacing: 9) {
              Circle().fill(statusColor).frame(width: 8, height: 8)
              Text(s.status).fontWeight(.medium)
              Divider().frame(height: 16)
              Text(clockText(s.ticks)).monospacedDigit()
            }.font(.system(size: 13)).padding(.horizontal, 13).frame(height: 32).background(
              t.back, in: Capsule()
            ).overlay(Capsule().stroke(t.line))
            Spacer()
          }
          Spacer()
          if let message = s.issue {
            HStack {
              Image(systemName: "exclamationmark.triangle.fill").foregroundStyle(orange)
              Text(message).font(.system(size: 13)).lineLimit(3).textSelection(.enabled)
              Spacer()
              Button("Reset") { s.reset() }
            }.padding(9).background(t.back, in: RoundedRectangle(cornerRadius: 9))
          } else {
            HStack {
              Label("Approximate positions", systemImage: "info.circle")
              Spacer()
              Text(
                s.snapshot?.ready == true
                  ? "Board initialized"
                  : s.ticks == 0 ? "Ready at reset vector" : "Initializing firmware")
            }.font(.system(size: 12)).foregroundStyle(t.sub)
          }
        }.padding(13)
      }.background(adaptive(0xf4f8fc, 0x1c242e))
    }
  }

  func property(_ title: String, _ value: String, _ color: Color? = nil) -> some View {
    HStack(spacing: 5) {
      Text(title).foregroundStyle(t.sub)
      Spacer(minLength: 4)
      Text(value).monospaced().foregroundStyle(color ?? t.text).textSelection(.enabled)
    }.font(.system(size: 13)).frame(height: 26)
  }
  func section(_ title: String) -> some View {
    HStack {
      Text(title).fontWeight(.semibold)
      Spacer()
    }.frame(height: 36)
  }
  func reg(_ i: Int) -> some View {
    property(
      registerNames[i], s.snapshot.map { hex32($0.regs[i]) } ?? "—",
      s.changed.contains(i) ? blue : nil)
  }
  var right: some View {
    VStack(spacing: 0) {
      HStack {
        Image(systemName: "slider.horizontal.3").foregroundStyle(blue)
        Text("Inspector").fontWeight(.semibold)
        Spacer()
        icon("doc.on.doc", "Copy registers") {
          guard let snap = s.snapshot else { return }
          NSPasteboard.general.clearContents()
          var rows = ["tick \(snap.ticks)", "VTOR \(hex32(snap.vtor))"]
          rows += zip(registerNames, snap.regs).map { "\($0) \(hex32($1))" }
          rows += zip(peripheralNames, snap.peripherals).map { "\($0) \($1.map(hex32) ?? "—")" }
          NSPasteboard.general.setString(rows.joined(separator: "\n"), forType: .string)
        }
      }.frame(height: 43)
      Divider()
      ScrollView(.vertical, showsIndicators: true) {
        VStack(alignment: .leading, spacing: 0) {
          section("Emulated Cortex-M3")
          property("Engine", "Rust · Thumb-2")
          property(
            "HCLK", s.snapshot.map { String(format: "%g MHz", Double($0.hclk) / 1e6) } ?? "—")
          property("Flash / RAM", "256 / \(s.ram) KiB")
          Divider().padding(.top, 9)
          section("Registers")
          ForEach([15, 13, 14, 16, 19, 17], id: \.self) { i in reg(i) }
          property("VTOR", s.snapshot.map { hex32($0.vtor) } ?? "—")
          DisclosureGroup("All CPU registers", isExpanded: $advanced) {
            ForEach([18, 20, 21, 22] + Array(0...12), id: \.self) { i in reg(i) }
          }.font(.system(size: 13, weight: .medium)).padding(.vertical, 7)
          DisclosureGroup("USART and SPI registers", isExpanded: $peripheralDetails) {
            ForEach(peripheralNames.indices, id: \.self) { i in
              let value: UInt32? = s.snapshot?.peripherals[i]
              property(
                peripheralNames[i], value.map(hex32) ?? "—",
                s.peripheralChanges.contains(i) ? blue : nil)
            }
          }.font(.system(size: 13, weight: .medium)).padding(.vertical, 7)
          Divider().padding(.top, 3)
          section("USART2 · DMA")
          property("RX · CH6", "\(s.recording.count(.rx)) B", blue)
          property("TX · CH7", "\(s.recording.count(.tx)) B", orange)
          property(
            "Version", s.snapshot?.version == true ? "64 B · CRC OK" : "—",
            s.snapshot?.version == true ? turquoise : nil)
          property("Responses", "\(s.snapshot?.replies ?? 0)")
          Divider().padding(.top, 9)
          section("TIM2 CH3 · Estimated LED")
          HStack(spacing: 8) {
            if let pct = s.snapshot?.ledPwmPct {
              Circle()
                .fill(t.accent.opacity(0.15 + 0.80 * pct / 100.0))
                .frame(width: 10, height: 10)
                .overlay(Circle().stroke(t.accent.opacity(0.4), lineWidth: 1))
              Text(String(format: "%.1f%%", pct))
                .monospaced()
                .foregroundStyle(t.text)
            } else {
              Circle().fill(Color.gray.opacity(0.25)).frame(width: 10, height: 10)
              Text("—").foregroundStyle(t.sub)
            }
            Text("PWM · not physically confirmed").font(.system(size: 11)).foregroundStyle(t.sub)
          }.frame(height: 26)
          Divider().padding(.top, 9)
          section("IMU Bosch · SPI2")
          property("SPI transfers", "\(s.recording.count(.spi)) B", turquoise)
          property("EXTI15 ↑", "\(s.snapshot?.edges ?? 0)", violet)
          property("IMU data", "\(s.snapshot?.dataBytes ?? 0) B")
          Text(
            s.snapshot?.motion == nil ? "Simulated stationary stimulus" : "IMU from the motion model"
          ).font(.caption).foregroundStyle(t.sub).padding(
            .vertical, 8)
        }.padding(.bottom, 15)
      }
    }.padding(.horizontal, 15).frame(width: 248).background(t.bar)
  }

  /// Linux UART0 + STM32 USART1 inline pane with start/stop controls at the top.
  var linuxConsolePaneWithControls: some View {
    VStack(spacing: 0) {
      HStack(spacing: 10) {
        Image(systemName: "cpu").foregroundStyle(Color(red: 0.43, green: 0.91, blue: 0.72))
        Text("Linux · Allwinner R16").fontWeight(.semibold)
        Text("·  \(linuxRun.phase)").foregroundStyle(t.sub)
        if linuxRun.running && !linuxRun.paused { ProgressView().controlSize(.mini) }
        Spacer()
        // Profile picker only when stopped
        if !linuxRun.running {
          Picker("Profile", selection: Binding(
            get: { s.linux.profile },
            set: { s.linux.profile = $0; s.linux.clear() }
          )) {
            ForEach(LinuxProfile.allCases, id: \.self) { p in Text(p.title).tag(p) }
          }.labelsHidden().pickerStyle(.menu).frame(maxWidth: 160)
        } else {
          Text(linuxRun.profile.title).foregroundStyle(t.sub).font(.system(size: 12))
        }
        // CORE counters (compact)
        if !linuxRun.counters.isEmpty {
          HStack(spacing: 8) {
            ForEach(["mcu", "tlv7", "tx", "virtual", "irq", "svc"], id: \.self) { key in
              if let val = linuxRun.counters[key] {
                VStack(spacing: 1) {
                  Text(key).font(.system(size: 9)).foregroundStyle(t.sub)
                  Text(val).font(.system(size: 10, design: .monospaced)).foregroundStyle(t.text)
                }
              }
            }
          }.padding(.horizontal, 6).padding(.vertical, 3)
            .background(t.line.opacity(0.4), in: RoundedRectangle(cornerRadius: 6))
        }
        // Use the current Linux run’s TIM2 channel 3 sample here. The standalone
        // MCU inspector has its own independent session.
        if let pct = linuxRun.liveLedPwmPct {
          HStack(spacing: 5) {
            Circle()
              .fill(t.accent.opacity(0.15 + 0.80 * pct / 100.0))
              .frame(width: 8, height: 8)
              .overlay(Circle().stroke(t.accent.opacity(0.35), lineWidth: 1))
            Text(String(format: "LED ~%.0f%%", pct))
              .font(.system(size: 11, design: .monospaced))
              .foregroundStyle(t.sub)
          }
          .help("Estimated LED brightness from TIM2 channel 3 in this Linux run. The physical LED connection is unverified.")
        }
        Button("Start", systemImage: "play.fill") { s.linux.start() }
          .buttonStyle(.borderedProminent).controlSize(.small).disabled(linuxRun.running)
        Button(linuxRun.paused ? "Resume" : "Pause",
               systemImage: linuxRun.paused ? "play" : "pause") { s.linux.togglePause() }
          .controlSize(.small).disabled(!linuxRun.running)
        Button("Stop", systemImage: "stop.fill") { s.linux.stop() }
          .controlSize(.small).disabled(!linuxRun.running)
      }.padding(.horizontal, 12).frame(height: 40).background(t.bar)
      Divider()
      PairedConsolePane(run: s.linux)
    }
  }

  var footer: some View {
    HStack(spacing: 10) {
      Image(systemName: "memorychip").foregroundStyle(t.aqua)
      Text("Local MCU").fontWeight(.semibold)
      Divider().frame(height: 14)
      Text("Tick \(String(s.ticks))").monospacedDigit().textSelection(.enabled)
      if s.running && s.measured > 0 {
        Text(String(format: "%.2f× actual", s.measured)).monospacedDigit()
      }
      Spacer()
      Text("Modelled time · 72 MHz")
      Divider().frame(height: 14)
      Text("STM32 only")
    }.padding(.horizontal, 16).font(.system(size: 12)).foregroundStyle(t.sub).frame(height: 29)
      .background(t.side)
  }
}

/// Only redraw the schematic when zoom, the selection, or the viewport changes.
private struct ChassisView: View, Equatable {
  let scale: Double
  let focus: Int
  var body: some View {
    Canvas { g, size in
      g.translateBy(x: size.width * (1 - scale) / 2, y: size.height * (1 - scale) / 2)
      g.scaleBy(x: scale, y: scale)
      bench(g, size, palette, live: true, focus: focus)
    }.clipped()
  }
}
