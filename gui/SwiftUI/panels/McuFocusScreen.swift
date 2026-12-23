// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI
import UniformTypeIdentifiers

/// MCU Focus: the same run seen through the STM32. Three columns: the CPU and
/// its peripherals, the bench diagram, the peripheral inspector with the
/// physical context. Only what the run delivers is real; the rest is "no
/// signal". The MCU bench (the STM32 alone) delivers the registers as well;
/// there, what belongs to Linux is "Not simulated". The USART1 log itself
/// stays in the Simulation screen's dock.
private enum L {
  static let cpu = String(localized: "Emulated Cortex-M3")
  static let engine = String(localized: "Engine")
  static let flash = String(localized: "Flash")
  static let ram = String(localized: "RAM")
  static let firmware = String(localized: "Firmware")
  static let registers = String(localized: "Registers")
  static let allRegisters = String(localized: "All CPU registers ›")
  static let allRegistersTip = String(localized: "The engine does not expose the CPU registers of a robot run yet.")
  static let peripherals = String(localized: "Peripherals")
  static let bench = String(localized: "MCU bench")
  static let subtitle = String(localized: "Focused view: Linux and the MCU keep running, in sync")
  static let inspector = String(localized: "Peripheral inspector")
  static let context = String(localized: "Physical context")
  static let openScene = String(localized: "Open scene ›")
  static let openSceneTip = String(localized: "Back to the Simulation screen")
  static let inStep = String(localized: "in step with Linux")
  static let unconfirmed = String(localized: "not physically confirmed")
  static let lastLine = String(localized: "Last line")
  static let noPose = String(localized: "No position yet")
  static let subtitleBench = String(localized: "Focused view: the MCU runs alone, Linux is not simulated")
  static let alone = String(localized: "MCU alone")
  static let benchStandIn = String(localized: "Not simulated · bench stands in")
  static let registersTip = String(localized: "Every core and serial peripheral register")
  static let nextReply = String(localized: "Next reply")
  static let nextReplyTip = String(localized: "Run until the MCU sends its next reply, then pause")
  static let nextIMU = String(localized: "Next IMU")
  static let nextIMUTip = String(localized: "Run until the MCU reads the IMU again, then pause")
  static let export = String(localized: "Export CSV")
  static let exportTransfers = String(localized: "Transfers…")
  static let exportScan = String(localized: "LiDAR Scan…")
  static let waitingReply = String(localized: "Until next reply")
  static let waitingIMU = String(localized: "Until next IMU read")
  static let released = String(localized: "released")
}

let registerNames =
  (0...12).map { "R" + String($0) } + [
    "SP", "LR", "PC", "xPSR", "PRIMASK", "CONTROL", "IPSR", "MSP", "PSP", "BASEPRI",
  ]

let peripheralNames = [
  "USART1 · SR", "USART1 · BRR", "USART1 · CR1", "USART1 · CR2", "USART1 · CR3",
  "USART2 · SR", "USART2 · BRR", "USART2 · CR1", "USART2 · CR2", "USART2 · CR3",
  "SPI2 · SR", "SPI2 · CR1", "SPI2 · CR2",
]

private func percent(_ duty: Double) -> String { String(format: "%.0f %%", duty * 100) }

private func bumperText(_ state: Snapshot?) -> String? {
  guard let mask = state?.sensors?.bumper else { return nil }
  switch mask & 3 {
  case 1: return String(localized: "left closed")
  case 2: return String(localized: "right closed")
  case 3: return String(localized: "both closed")
  default: return String(localized: "open")
  }
}

/// A CSV the bench recorded, written where the user chooses.
@MainActor private func export(_ run: LinuxRun, name: String, text: () throws -> String) {
  do {
    let csv = try text()
    let panel = NSSavePanel()
    panel.nameFieldStringValue = "\(name)-\(run.bench?.ticks ?? 0).csv"
    panel.allowedContentTypes = [.commaSeparatedText]
    if panel.runModal() == .OK, let url = panel.url { try csv.write(to: url, atomically: true, encoding: .utf8) }
  } catch { run.failure = error.localizedDescription }
}

private func bytes(_ n: Int) -> String { String(localized: "\(n) B") }
private func atLeast(_ n: Int) -> String { String(localized: "≥ \(n) B") }

/// Counts per peripheral, from the traced MCU transfers; nil without a source.
@MainActor private struct Volumes {
  let run: LinuxRun
  private var traced: Bool { run.running || run.mcuTransfers > 0 }
  private func count(_ c: Channel) -> Int { run.mcuRecording.count(c) }

  var usart1: Int? { traced ? count(.console) : nil }
  var usart2: Int? { traced ? count(.tx) + count(.rx) : nil }
  var spi2: Int? { traced ? count(.spi) : nil }
  var edges: Int? { traced ? count(.drdy) + count(.left) + count(.right) : nil }

  func text(_ p: McuPeripheral) -> String? {
    // With unrecorded spans in the run, a total is only a lower bound.
    let partial = !run.traceGaps.isEmpty
    switch p {
    case .usart1: return usart1.map(partial ? atLeast : bytes)
    case .usart2: return usart2.map(partial ? atLeast : bytes)
    case .spi2: return spi2.map(partial ? atLeast : bytes)
    case .timers: return nil
    case .gpio: return edges.map { partial ? String(localized: "≥ \($0) edges") : String(localized: "\($0) edges") }
    }
  }
}

struct McuFocusScreen: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  var body: some View {
    HStack(spacing: 0) {
      CpuColumn(ui: ui, run: run).frame(width: 300)
      Divider()
      McuBench(ui: ui, run: run).frame(maxWidth: .infinity)
      Divider()
      PeripheralColumn(ui: ui, run: run).frame(width: 340)
    }
    .background(Theme.window)
  }
}

// MARK: - Left: CPU and peripherals

private struct CpuColumn: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  @State private var allRegisters = false

  private var registers: [(String, String?)] {
    let s = run.bench
    func reg(_ i: Int) -> String? { s.map { hex32($0.regs[i]) } }
    return [
      ("PC", reg(15)), ("SP", reg(13)), ("LR", reg(14)), ("xPSR", reg(16)), ("IPSR", reg(19)),
      ("PRIMASK", reg(17)), ("VTOR", s.map { hex32($0.vtor) }),
    ]
  }

  private var waiting: String? {
    switch run.benchUntil {
    case .reply: L.waitingReply
    case .imu: L.waitingIMU
    case nil: nil
    }
  }

  var body: some View {
    let volumes = Volumes(run: run)
    ScrollView {
      VStack(alignment: .leading, spacing: 18) {
        VStack(alignment: .leading, spacing: 6) {
          PanelHeader(title: L.cpu) { Text(run.running ? waiting ?? run.phase : "") }
          KeyValueRow(key: L.engine, value: run.localMCU ? "Rust · MMIO" : "Rust · Thumb-2")
          KeyValueRow(
            key: "HCLK",
            value: run.localMCU ? nil : run.bench.map { "\($0.hclk / 1_000_000) MHz" } ?? "72 MHz")
          KeyValueRow(key: L.flash, value: run.localMCU ? nil : "256 KiB")
          if run.isBench {
            KeyValueRow(key: L.ram, value: "64 KiB")
          } else {
            KeyValueRow(key: L.ram, value: nil)
          }
          KeyValueRow(key: L.firmware, value: run.mcuFile)
        }
        if run.isBench { benchCommands }
        VStack(alignment: .leading, spacing: 6) {
          Text(L.registers).font(.headline)
          ForEach(registers, id: \.0) { name, value in
            KeyValueRow(key: name, value: value)
          }
          Button(L.allRegisters) { allRegisters = true }
            .buttonStyle(.link).disabled(run.bench == nil)
            .help(run.bench == nil ? L.allRegistersTip : L.registersTip)
            .popover(isPresented: $allRegisters, arrowEdge: .trailing) {
              if let state = run.bench { AllRegisters(state: state) }
            }
        }
        VStack(alignment: .leading, spacing: 6) {
          Text(L.peripherals).font(.headline)
          VStack(spacing: 2) {
            ForEach(McuPeripheral.allCases) { p in
              let selected = ui.selectedPeripheral == p
              Button {
                ui.selectedPeripheral = p
              } label: {
                HStack {
                  Text(p.title).fontWeight(selected ? .semibold : .regular)
                  Spacer()
                  if let v = volumes.text(p) {
                    Text(v).font(.system(.callout, design: .monospaced)).monospacedDigit()
                  } else {
                    NoSignal().font(.callout)
                  }
                }
                .padding(.horizontal, 8).frame(height: 28).contentShape(Rectangle())
                .background(selected ? Color.accentColor.opacity(0.18) : .clear, in: RoundedRectangle(cornerRadius: 6))
                .overlay(alignment: .leading) {
                  if selected { Capsule().fill(Color.accentColor).frame(width: 3, height: 16) }
                }
              }
              .buttonStyle(.plain)
              .accessibilityAddTraits(selected ? .isSelected : [])
            }
          }
        }
      }
      .padding(16)
    }
    .background(Theme.panel)
  }
}

extension CpuColumn {
  /// What only the bench offers besides the toolbar.
  fileprivate var benchCommands: some View {
    VStack(alignment: .leading, spacing: 8) {
      Text(L.bench).font(.headline)
      HStack(spacing: 8) {
        Button(L.nextReply) { run.runBench(until: .reply) }.help(L.nextReplyTip)
        Button(L.nextIMU) { run.runBench(until: .imu) }.help(L.nextIMUTip)
      }
      .disabled(!run.running || run.bench == nil)
      Menu(L.export) {
        Button(L.exportTransfers) {
          export(run, name: "S50-transfers") {
            guard let api = run.mcuRecording.api else { throw CocoaError(.executableLink) }
            return try api.transfersCSV(run.mcuRecording.all)
          }
        }
        .disabled(run.mcuRecording.all.isEmpty)
        Button(L.exportScan) { export(run, name: "S50-LiDAR") { try run.mcuRecording.scan.csv() } }
          .disabled(run.scanBeams.isEmpty)
      }
      .fixedSize()
    }
  }
}

private struct AllRegisters: View {
  let state: Snapshot

  private var rows: [(String, String)] {
    zip(registerNames, state.regs).map { ($0, hex32($1)) }
      + zip(peripheralNames, state.peripherals).map { ($0, $1.map(hex32) ?? "—") }
  }

  var body: some View {
    ScrollView {
      Text(rows.map { $0.0.padding(toLength: 14, withPad: " ", startingAt: 0) + $0.1 }.joined(separator: "\n"))
        .font(.system(size: 12, design: .monospaced))
        .textSelection(.enabled)
        .padding(14)
    }
    .frame(width: 280, height: 460)
    .accessibilityLabel(Text(L.registers))
  }
}

// MARK: - Centre: the bench diagram

private struct BenchNode: Identifiable {
  enum Side { case left, right }
  let id: String
  let side: Side
  let title: String
  let subtitle: String
  /// The label on the connection: protocol and value.
  let link: String
  let value: String?
  let peripheral: McuPeripheral?
  var dotted = false
  var note: String? = nil
  var accessibleName: String
}

private struct McuBench: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  private var nodes: [BenchNode] {
    let v = Volumes(run: run)
    let traced = run.running || run.mcuTransfers > 0
    let rec = run.mcuRecording
    let led = run.liveLedPwmPct.map { String(format: "%.1f %%", $0) }
    var encoders = Strings.noSignal, encoderName = "Encoders", bumper = "GPIO"
    if case .success(let robot) = ui.geometry {
      let w = robot.wheels[0]
      let ticks = String(format: "%.0f", w.ticksPerRev)
      let rate = w.sampleHz.map { String(format: "%.0f Hz", $0) }
      encoders = ["\(ticks) pulses/rev", rate].compactMap { $0 }.joined(separator: " · ")
      encoderName = ["Encoders, \(ticks) pulses per revolution", rate].compactMap { $0 }.joined(separator: ", ")
      bumper = String(format: "GPIO · threshold %g mm", robot.bumperTrigger * 1000)
    }
    let rx = traced ? bytes(rec.count(.rx)) + " ↓ " : nil
    let tx = traced ? bytes(rec.count(.tx)) + " ↑" : nil
    let uart2 = (rx != nil && tx != nil) ? rx! + tx! : nil
    let bench = run.isBench ? run.bench : nil
    let duty = bench?.motion?.duty
    return [
      BenchNode(id: "allwinner-r16", side: .left, title: "Allwinner R16",
        subtitle: run.isBench ? L.benchStandIn : run.hasLinux ? "Linux · UART0" : "MMIO · UART0",
        link: run.localMCU ? "USART2" : "USART2 · DMA", value: uart2, peripheral: .usart2,
        accessibleName: "Allwinner R16, USART2 link"),
      BenchNode(id: "usart1", side: .left, title: String(localized: "USART1 console"),
        subtitle: String(localized: "read-only"), link: "USART1", value: v.usart1.map(bytes),
        peripheral: .usart1, accessibleName: "USART1 console"),
      BenchNode(id: "buttons", side: .left, title: String(localized: "Buttons A · B · C"),
        subtitle: "Start/Clean · Dock/Home · Spot", link: "GPIO · A·B·C", value: bench.map { _ in L.released }, peripheral: .gpio,
        accessibleName: "Buttons A, B, C"),
      BenchNode(id: "led", side: .left, title: "LED · TIM2 CH3", subtitle: L.unconfirmed,
        link: "PWM", value: led, peripheral: .timers, dotted: true, note: L.unconfirmed,
        accessibleName: "LED on TIM2 channel 3, not physically confirmed"),
      BenchNode(id: "imu", side: .right, title: String(localized: "Bosch IMU"), subtitle: "SPI2 · DRDY",
        link: "SPI2 · DRDY", value: traced ? bytes(rec.count(.spi)) + " · " + String(localized: "\(rec.count(.drdy)) edges") : nil,
        peripheral: .spi2, accessibleName: "Bosch IMU, SPI2, data ready"),
      BenchNode(id: "left", side: .right, title: String(localized: "Left motor"), subtitle: "TIM3 · PWM",
        link: "PWM", value: duty.map { percent($0[0]) }, peripheral: .timers, accessibleName: "Left motor, TIM3 PWM"),
      BenchNode(id: "right", side: .right, title: String(localized: "Right motor"), subtitle: "TIM3 · PWM",
        link: "PWM", value: duty.map { percent($0[1]) }, peripheral: .timers, accessibleName: "Right motor, TIM3 PWM"),
      BenchNode(id: "enc", side: .right, title: String(localized: "Encoders"), subtitle: encoders,
        link: "EXTI", value: traced ? "L \(rec.count(.left)) / R \(rec.count(.right))" : nil,
        peripheral: .gpio, accessibleName: encoderName),
      BenchNode(id: "bumper", side: .right, title: String(localized: "Bumper"), subtitle: bumper,
        link: "GPIO", value: bumperText(bench), peripheral: .gpio, accessibleName: "Bumper, \(bumper)"),
    ]
  }

  var body: some View {
    VStack(spacing: 0) {
      HStack {
        Text(L.bench).font(.headline)
        Text("·").foregroundStyle(.secondary)
        Text(run.mcuFile ?? Strings.noSignal)
          .foregroundStyle(.secondary)
        Spacer()
        Text(run.isBench ? L.subtitleBench : L.subtitle).font(.caption).foregroundStyle(.secondary)
      }
      .padding(.horizontal, 16).frame(height: 40)
      Divider()
      GeometryReader { proxy in
        diagram(proxy.size)
      }
      .padding(12)
    }
    .background(Theme.wellBackground)
  }

  private func diagram(_ size: CGSize) -> some View {
    let all = nodes
    let left = all.filter { $0.side == .left }
    let right = all.filter { $0.side == .right }
    let nodeW = min(210.0, size.width * 0.27)
    let chipW = min(210.0, size.width * 0.30)
    let chipX = size.width / 2
    let cardH = 54.0
    func rowY(_ i: Int, _ n: Int) -> Double {
      let step = (size.height - 16) / Double(n)
      return 8 + step * (Double(i) + 0.5)
    }
    return ZStack {
      // Links first, so the cards sit on top of their ends.
      Canvas { g, _ in
        for (i, node) in left.enumerated() {
          line(&g, node, from: nodeW, to: chipX - chipW / 2, y: rowY(i, left.count))
        }
        for (i, node) in right.enumerated() {
          line(&g, node, from: chipX + chipW / 2, to: size.width - nodeW, y: rowY(i, right.count))
        }
      }
      // Link labels.
      ForEach(Array(left.enumerated()), id: \.element.id) { i, node in
        linkLabel(node).position(x: (nodeW + chipX - chipW / 2) / 2, y: rowY(i, left.count) - 14)
      }
      ForEach(Array(right.enumerated()), id: \.element.id) { i, node in
        linkLabel(node).position(x: (chipX + chipW / 2 + size.width - nodeW) / 2, y: rowY(i, right.count) - 14)
      }
      chip.frame(width: chipW, height: size.height - 16).position(x: chipX, y: size.height / 2)
      ForEach(Array(left.enumerated()), id: \.element.id) { i, node in
        card(node).frame(width: nodeW, height: cardH).position(x: nodeW / 2, y: rowY(i, left.count))
      }
      ForEach(Array(right.enumerated()), id: \.element.id) { i, node in
        card(node).frame(width: nodeW, height: cardH)
          .position(x: size.width - nodeW / 2, y: rowY(i, right.count))
      }
    }
  }

  private func line(_ g: inout GraphicsContext, _ node: BenchNode, from: Double, to: Double, y: Double) {
    let selected = node.peripheral == ui.selectedPeripheral
    var path = Path()
    path.move(to: CGPoint(x: from, y: y))
    path.addLine(to: CGPoint(x: to, y: y))
    g.stroke(
      path, with: .color(selected ? Color.accentColor : Color.secondary),
      style: StrokeStyle(lineWidth: selected ? 4 : 2, dash: node.dotted ? [3, 4] : []))
  }

  private func linkLabel(_ node: BenchNode) -> some View {
    VStack(spacing: 0) {
      Text(node.link).font(.system(size: 10, weight: .semibold, design: .monospaced))
      if let v = node.value {
        Text(v).font(.system(size: 10, design: .monospaced)).monospacedDigit()
      } else {
        Text(Strings.noSignal).font(.system(size: 10, design: .monospaced)).foregroundStyle(.secondary)
      }
    }
    .padding(.horizontal, 4).background(Theme.wellBackground)
    .accessibilityHidden(true)
  }

  private func card(_ node: BenchNode) -> some View {
    let selected = node.peripheral == ui.selectedPeripheral
    return Button {
      if let p = node.peripheral { ui.selectedPeripheral = p }
    } label: {
      VStack(alignment: .leading, spacing: 1) {
        Text(node.title).font(.callout.weight(.semibold)).lineLimit(1)
        Text(node.subtitle).font(.caption).foregroundStyle(.secondary).lineLimit(1)
      }
      .frame(maxWidth: .infinity, alignment: .leading).padding(.horizontal, 10)
      .frame(maxHeight: .infinity)
      .background(Theme.panel, in: RoundedRectangle(cornerRadius: 10))
      .overlay(
        RoundedRectangle(cornerRadius: 10)
          .strokeBorder(selected ? Color.accentColor : Theme.hairline, lineWidth: selected ? 2 : 1))
    }
    .buttonStyle(.plain)
    .help(node.title + " · " + node.subtitle)
    .accessibilityLabel(Text(node.accessibleName))
    .accessibilityValue(Text(node.value ?? Strings.noSignal))
    .accessibilityAddTraits(selected ? .isSelected : [])
  }

  private func chipValue(_ name: String) -> String? {
    guard let s = run.bench else { return nil }
    switch name {
    case "PC": return hex32(s.regs[15])
    case "SP": return hex32(s.regs[13])
    default: return String(s.ticks)
    }
  }

  private var chip: some View {
    VStack(spacing: 6) {
      Text("STM32F103").font(.title3.weight(.bold))
      Text("Cortex-M3 · 72 MHz").font(.caption).foregroundStyle(.secondary)
      Divider().padding(.vertical, 4)
      VStack(spacing: 3) {
        ForEach(["PC", "SP", "Tick"], id: \.self) { name in
          HStack(spacing: 4) {
            Text(name).foregroundStyle(.secondary)
            if let value = chipValue(name) { Text(value).monospacedDigit() } else { NoSignal() }
          }
          .font(.system(size: 11, design: .monospaced))
        }
      }
      Spacer(minLength: 0)
      Text(run.isBench ? L.alone : L.inStep).font(.caption).foregroundStyle(.secondary)
    }
    .padding(14).frame(maxWidth: .infinity, maxHeight: .infinity)
    .background(Theme.panel, in: RoundedRectangle(cornerRadius: 12))
    .overlay(RoundedRectangle(cornerRadius: 12).strokeBorder(Color.primary.opacity(0.5), lineWidth: 2))
    .accessibilityElement(children: .combine)
  }
}

// MARK: - Right: inspector and physical context

private struct PeripheralColumn: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  var body: some View {
    ScrollView {
      VStack(alignment: .leading, spacing: 20) {
        PeripheralInspector(peripheral: ui.selectedPeripheral, run: run)
        VStack(alignment: .leading, spacing: 8) {
          PanelHeader(title: L.context) {
            Button(L.openScene) { ui.screen = .simulation }
              .buttonStyle(.link).help(L.openSceneTip)
          }
          PhysicalContext(run: run)
        }
      }
      .padding(16)
    }
    .background(Theme.panel)
  }
}

private struct PeripheralInspector: View {
  let peripheral: McuPeripheral
  @ObservedObject var run: LinuxRun

  private func n(_ c: Channel, _ unit: String = "B") -> String? {
    (run.running || run.mcuTransfers > 0) ? "\(run.mcuRecording.count(c)) \(unit)" : nil
  }

  /// The bench's last answer; nil for a robot run, which reports no such state.
  private var state: Snapshot? { run.isBench ? run.bench : nil }

  private func status(_ i: Int) -> String? { state?.peripherals[i].map(hex32) }

  var body: some View {
    VStack(alignment: .leading, spacing: 6) {
      PanelHeader(title: L.inspector) { Text(peripheral.title) }
      switch peripheral {
      case .usart2:
        KeyValueRow(key: "RX · CH6", value: n(.rx))
        KeyValueRow(key: "TX · CH7", value: n(.tx))
        KeyValueRow(
          key: String(localized: "Version"),
          value: state.map { $0.version ? "64 B · CRC OK" : String(localized: "Pending") })
        KeyValueRow(key: String(localized: "Responses"), value: state.map { String($0.replies) })
        KeyValueRow(key: "TLV 7", value: state.map { _ in String(run.mcuRecording.reports.count) })
        KeyValueRow(
          key: String(localized: "Request"),
          value: state?.motion.map {
            String(format: "%.0f mm/s · %.2f rad/s", $0.command[0] * 1000, $0.command[1])
          })
        KeyValueRow(key: String(localized: "MCU tick"), value: state.map { String($0.ticks) })
        if run.isBench { KeyValueRow(key: "SR", value: status(5)) }
      case .usart1:
        KeyValueRow(key: "TX", value: n(.console))
        KeyValueRow(key: L.lastLine, value: run.mcuLog.last)
        if run.isBench { KeyValueRow(key: "SR", value: status(0)) }
      case .spi2:
        KeyValueRow(key: String(localized: "Transfers"), value: n(.spi))
        KeyValueRow(key: "DRDY", value: n(.drdy, String(localized: "edges")))
        // The bench reports the edges and bytes below, not a rate.
        if !run.isBench { KeyValueRow(key: String(localized: "IMU rate"), value: nil) }
        if run.isBench {
          KeyValueRow(key: String(localized: "IMU bytes"), value: state.map { "\($0.dataBytes) B" })
          KeyValueRow(key: "SR", value: status(10))
        }
      case .timers:
        KeyValueRow(key: "TIM2 CH3 · LED", value: run.liveLedPwmPct.map { String(format: "%.1f %%", $0) })
        KeyValueRow(key: "TIM3 · left", value: state?.motion.map { percent($0.duty[0]) })
        KeyValueRow(key: "TIM3 · right", value: state?.motion.map { percent($0.duty[1]) })
      case .gpio:
        KeyValueRow(key: "PE9 · " + String(localized: "left"), value: n(.left, String(localized: "edges")))
        KeyValueRow(key: "PE11 · " + String(localized: "right"), value: n(.right, String(localized: "edges")))
        KeyValueRow(key: "EXTI15 · DRDY", value: n(.drdy, String(localized: "edges")))
        KeyValueRow(key: String(localized: "Buttons"), value: state.map { _ in L.released })
        KeyValueRow(key: String(localized: "Bumper"), value: bumperText(state))
      }
    }
  }
}

/// A small top view around the robot: the trail and the lidar echoes, from
/// the run's own position and scan. No contact marker: nothing reports one.
private struct PhysicalContext: View {
  @ObservedObject var run: LinuxRun

  var body: some View {
    ZStack {
      if let pose = run.livePose {
        Canvas { g, size in
          let span = 3.0  // metres across the shorter side
          let s = min(size.width, size.height) / span
          let c = CGPoint(x: size.width / 2, y: size.height / 2)
          func map(_ x: Double, _ y: Double) -> CGPoint {
            CGPoint(x: c.x + (x - pose.x) * s, y: c.y - (y - pose.y) * s)
          }
          var trail = Path()
          for (i, q) in run.poseTrail.enumerated() {
            let m = map(q.x, q.y)
            if i == 0 { trail.move(to: m) } else { trail.addLine(to: m) }
          }
          g.stroke(trail, with: .color(Color.accentColor), style: StrokeStyle(lineWidth: 2.5, lineCap: .round, lineJoin: .round))
          for beam in run.scanBeams where beam.distance > 0 {
            let m = map(beam.x, beam.y)
            g.fill(Path(ellipseIn: CGRect(x: m.x - 1.5, y: m.y - 1.5, width: 3, height: 3)), with: .color(Theme.linuxDomain))
          }
          if let robot = try? run.geometry.get() {
            let r = robot.radius * s, centre = robot.shellCentre(x: pose.x, y: pose.y, yaw: pose.yaw)
            let c = map(centre.x, centre.y)
            g.fill(Path(ellipseIn: CGRect(x: c.x - r, y: c.y - r, width: 2 * r, height: 2 * r)), with: .color(Theme.panel))
            g.stroke(Path(ellipseIn: CGRect(x: c.x - r, y: c.y - r, width: 2 * r, height: 2 * r)), with: .color(.primary), lineWidth: 1.5)
            var heading = Path()
            heading.move(to: c)
            heading.addLine(to: CGPoint(x: c.x + cos(pose.yaw) * r * 1.6, y: c.y - sin(pose.yaw) * r * 1.6))
            g.stroke(heading, with: .color(.primary), lineWidth: 2)
          }
        }
      } else {
        VStack(spacing: 4) {
          Text(L.noPose).foregroundStyle(.secondary)
          NoSignal()
        }
      }
    }
    .frame(height: 200).frame(maxWidth: .infinity)
    .background(Theme.wellBackground, in: RoundedRectangle(cornerRadius: 10))
    .clipShape(RoundedRectangle(cornerRadius: 10))
    .accessibilityElement(children: .ignore)
    .accessibilityLabel(Text(L.context))
    .accessibilityValue(Text(run.livePose.map { String(format: "X %.2f m, Y %.2f m", $0.x, $0.y) } ?? Strings.noSignal))
  }
}
