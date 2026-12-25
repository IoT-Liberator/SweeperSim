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
let registerNames =
  (0...12).map { "R" + String($0) } + [
    "SP", "LR", "PC", "xPSR", "PRIMASK", "CONTROL", "IPSR", "MSP", "PSP", "BASEPRI",
  ]

let peripheralNames = [
  "USART1 · SR", "USART1 · BRR", "USART1 · CR1", "USART1 · CR2", "USART1 · CR3",
  "USART2 · SR", "USART2 · BRR", "USART2 · CR1", "USART2 · CR2", "USART2 · CR3",
  "SPI2 · SR", "SPI2 · CR1", "SPI2 · CR2",
]


private func bumperText(_ mask: UInt32?) -> String? {
  guard let mask else { return nil }
  switch mask & 3 {
  case 1: return L.mcuNodeLeftClosed
  case 2: return L.mcuNodeRightClosed
  case 3: return L.mcuNodeBothClosed
  default: return L.sensorValueOpen
  }
}

/// A CSV the bench recorded, written where the user chooses.
@MainActor private func export(_ run: RobotRun, name: String, text: () throws -> String) {
  do {
    let csv = try text()
    let panel = NSSavePanel()
    panel.nameFieldStringValue = "\(name)-\(run.bench?.ticks ?? 0).csv"
    panel.allowedContentTypes = [.commaSeparatedText]
    if panel.runModal() == .OK, let url = panel.url {
      Task { if let failed = await writeCSV(csv, to: url) { run.failure = failed } }
    }
  } catch { run.failure = L.errorCsv(detail: error.localizedDescription) }
}

private func bytes(_ n: Int) -> String { "\(n) B" }
private func atLeast(_ n: Int) -> String { "≥ \(n) B" }

/// Counts per peripheral, from the traced MCU transfers; nil without a source.
@MainActor private struct Volumes {
  let run: RobotRun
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
    case .gpio: return edges.map { partial ? "≥ \(L.mcuNodeEdges(n: $0))" : L.mcuNodeEdges(n: $0) }
    }
  }
}

struct McuFocusScreen: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  var body: some View {
    HStack(spacing: 0) {
      CpuColumn(ui: ui, run: run).frame(width: 300)
      Divider()
      McuBench(ui: ui, run: run, live: run.robotLive).frame(maxWidth: .infinity)
      Divider()
      PeripheralColumn(ui: ui, run: run, live: run.robotLive).frame(width: 340)
    }
    .background(Theme.window)
  }
}

// MARK: - Left: CPU and peripherals

private struct CpuColumn: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  @State private var allRegisters = false

  private var registers: [(String, String?)] {
    let s = run.bench
    func reg(_ name: String) -> String? { s?.register(name).map(hex32) }
    return [
      ("PC", reg("pc")), ("SP", reg("sp")), ("LR", reg("lr")), ("xPSR", reg("xpsr")), ("IPSR", reg("ipsr")),
      ("PRIMASK", reg("primask")), ("VTOR", reg("vtor")),
    ]
  }

  private var waiting: String? {
    switch run.benchUntil {
    case .reply: L.benchWaitingReply
    case .imu: L.benchWaitingImu
    case nil: nil
    }
  }

  var body: some View {
    let volumes = Volumes(run: run)
    ScrollView {
      VStack(alignment: .leading, spacing: 18) {
        VStack(alignment: .leading, spacing: 6) {
          PanelHeader(title: L.mcuEmulatedCore(core: run.robot.motion?.core ?? L.termMcu)) { Text(run.running ? waiting ?? run.phase : "") }
          KeyValueRow(key: L.mcuEngine, value: run.localMCU ? "Rust · MMIO" : "Rust · Thumb-2")
          KeyValueRow(
            key: "HCLK",
            value: run.localMCU ? nil : run.bench.map { "\($0.hclk / 1_000_000) MHz" } ?? "72 MHz")
          KeyValueRow(key: L.mcuFlash, value: run.localMCU ? nil : "256 KiB")
          if run.isBench {
            KeyValueRow(key: L.mcuRam, value: "64 KiB")
          } else {
            KeyValueRow(key: L.mcuRam, value: nil)
          }
          KeyValueRow(key: L.mcuFirmware, value: run.mcuFile)
        }
        if run.isBench { benchCommands }
        VStack(alignment: .leading, spacing: 6) {
          Text(L.mcuRegisters).font(.headline)
          if run.isBench {
            ForEach(registers, id: \.0) { name, value in
              KeyValueRow(key: name, value: value)
            }
            Button("\(L.mcuAllRegisters) ›") { allRegisters = true }
              .buttonStyle(.link).disabled(run.bench == nil)
              .help(run.bench == nil ? L.mcuNoRegisters : L.mcuCoreRegisters)
              .popover(isPresented: $allRegisters, arrowEdge: .trailing) {
                if let state = run.bench { AllRegisters(state: state) }
              }
          } else {
            Text(L.mcuNoRegisters).font(.callout).foregroundStyle(.secondary)
          }
        }
        VStack(alignment: .leading, spacing: 6) {
          Text(L.mcuPeripherals).font(.headline)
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
      Text(L.benchTitle).font(.headline)
      HStack(spacing: 8) {
        Button(L.benchNextReply) { run.runBench(until: .reply) }.help(L.benchUntilReplyTip)
        Button(L.benchNextImu) { run.runBench(until: .imu) }.help(L.benchUntilImuTip)
      }
      .disabled(!run.running || run.bench == nil)
      Menu(L.latestExport) {
        Button(L.latestExportTransfers) {
          export(run, name: "S50-transfers") {
            guard let api = run.mcuRecording.api else { throw CocoaError(.executableLink) }
            return try api.transfersCSV(run.mcuRecording.all, gaps: run.traceGaps)
          }
        }
        .disabled(run.mcuRecording.all.isEmpty)
        Button(L.latestExportScan) { export(run, name: "S50-LiDAR") { try run.mcuRecording.scan.csv() } }
          .disabled(run.scanBeams.isEmpty)
      }
      .fixedSize()
    }
  }
}

private struct AllRegisters: View {
  let state: BenchState

  private var rows: [(String, String)] {
    let named = Array(zip(registerNames, coreRegisters)) + Array(zip(peripheralNames, portRegisters))
    return named.map { ($0, state.register($1).map(hex32) ?? "—") }
  }

  var body: some View {
    ScrollView {
      Text(rows.map { $0.0.padding(toLength: 14, withPad: " ", startingAt: 0) + $0.1 }.joined(separator: "\n"))
        .font(.system(size: 12, design: .monospaced))
        .textSelection(.enabled)
        .padding(14)
    }
    .frame(width: 280, height: 460)
    .accessibilityLabel(Text(L.mcuRegisters))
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
  let run: RobotRun
  @ObservedObject var live: RobotLive

  private var nodes: [BenchNode] {
    let v = Volumes(run: run)
    let traced = run.running || run.mcuTransfers > 0
    let rec = run.mcuRecording
    let led = run.liveLedPwmPct.map { String(format: "%.1f %%", $0) }
    var encoders = L.sensorValueNoSignal, encoderName = L.mcuNodeEncoders, bumper = "GPIO"
    if case .success(let robot) = ui.geometry {
      let w = robot.wheels[0]
      let rate = w.sampleHz.map { String(format: "%.0f Hz", $0) }
      encoders = [L.sensorDetailPulsesPerTurn(n: Int(w.ticksPerRev.rounded())), rate].compactMap { $0 }.joined(separator: " · ")
      encoderName = [L.mcuNodeEncoders, L.sensorDetailPulsesPerTurn(n: Int(w.ticksPerRev.rounded())), rate].compactMap { $0 }.joined(separator: ", ")
      bumper = "GPIO · " + L.mcuNodeThreshold(distance: String(format: "%g", robot.bumperTrigger * 1000))
    }
    let rx = traced ? bytes(rec.count(.rx)) + " ↓ " : nil
    let tx = traced ? bytes(rec.count(.tx)) + " ↑" : nil
    let uart2 = (rx != nil && tx != nil) ? rx! + tx! : nil
    let bench = run.isBench ? run.bench : nil
    let outputs = run.mcuOutputs(live.latest)
    let duty = outputs.duty
    let linuxChip = run.robot.linux?.chip ?? L.termLinuxCpu
    return [
      BenchNode(id: "allwinner-r16", side: .left, title: linuxChip,
        subtitle: run.isBench ? L.mcuBenchStandsIn : run.hasLinux ? L.mcuNodeLinuxCpu(port: "UART0") : "MMIO · UART0",
        link: run.localMCU ? "USART2" : "USART2 · DMA", value: uart2, peripheral: .usart2,
        accessibleName: L.mcuNodeLink(port: "\(linuxChip), USART2")),
      BenchNode(id: "usart1", side: .left, title: L.mcuNodeConsole(port: "USART1"),
        subtitle: L.mcuNodeReadonly, link: "USART1", value: v.usart1.map(bytes),
        peripheral: .usart1, accessibleName: L.mcuNodeConsole(port: "USART1")),
      BenchNode(id: "buttons", side: .left, title: L.mcuNodeButtons,
        subtitle: "\(L.keysStart) · \(L.keysDock) · \(L.keysSpot)", link: "GPIO · A·B·C", value: bench.map { _ in L.mcuNodeReleased }, peripheral: .gpio,
        accessibleName: L.mcuNodeButtons),
      BenchNode(id: "led", side: .left, title: "LED · TIM2 CH3", subtitle: L.mcuUnconfirmed,
        link: "PWM", value: led, peripheral: .timers, dotted: true, note: L.mcuUnconfirmed,
        accessibleName: L.mcuNodeSpoken(node: "LED · TIM2 CH3", detail: L.mcuUnconfirmed)),
      BenchNode(id: "imu", side: .right, title: L.mcuNodeImu, subtitle: "SPI2 · DRDY",
        link: "SPI2 · DRDY", value: traced ? bytes(rec.count(.spi)) + " · " + L.mcuNodeEdges(n: rec.count(.drdy)) : nil,
        peripheral: .spi2, accessibleName: L.mcuNodeSpoken(node: L.mcuNodeImu, detail: "SPI2, " + L.mcuNodeDataReady)),
      BenchNode(id: "left", side: .right, title: L.mcuNodeLeftMotor, subtitle: "TIM3 · PWM",
        link: "PWM", value: duty.map { Units.percent($0[0]) + " %" }, peripheral: .timers, accessibleName: L.mcuNodeSpoken(node: L.mcuNodeLeftMotor, detail: "TIM3 PWM")),
      BenchNode(id: "right", side: .right, title: L.mcuNodeRightMotor, subtitle: "TIM3 · PWM",
        link: "PWM", value: duty.map { Units.percent($0[1]) + " %" }, peripheral: .timers, accessibleName: L.mcuNodeSpoken(node: L.mcuNodeRightMotor, detail: "TIM3 PWM")),
      BenchNode(id: "enc", side: .right, title: L.mcuNodeEncoders, subtitle: encoders,
        link: "EXTI", value: traced ? "L \(rec.count(.left)) / R \(rec.count(.right))" : nil,
        peripheral: .gpio, accessibleName: encoderName),
      BenchNode(id: "bumper", side: .right, title: L.sensorBumper, subtitle: bumper,
        link: "GPIO", value: bumperText(outputs.bumper), peripheral: .gpio, accessibleName: L.mcuNodeSpoken(node: L.sensorBumper, detail: bumper)),
    ]
  }

  var body: some View {
    VStack(spacing: 0) {
      HStack {
        Text(L.benchTitle).font(.headline)
        Text("·").foregroundStyle(.secondary)
        Text(run.mcuFile ?? L.sensorValueNoSignal)
          .foregroundStyle(.secondary)
        Spacer()
        Text(run.isBench ? L.mcuRunsAlone : L.mcuRunsWithLinux).font(.caption).foregroundStyle(.secondary)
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
        Text(L.sensorValueNoSignal).font(.system(size: 10, design: .monospaced)).foregroundStyle(.secondary)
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
    .accessibilityValue(Text(node.value ?? L.sensorValueNoSignal))
    .accessibilityAddTraits(selected ? .isSelected : [])
  }

  private func chipValue(_ name: String) -> String? {
    switch name {
    case "PC": return run.bench?.register("pc").map(hex32)
    case "SP": return run.bench?.register("sp").map(hex32)
    default: return run.mcuOutputs(live.latest).ticks.map { String($0) }
    }
  }

  private var chip: some View {
    VStack(spacing: 6) {
      Text(run.robot.motion?.chip ?? L.termMcu).font(.title3.weight(.bold))
      Text([run.robot.motion?.core, "72 MHz"].compactMap { $0 }.joined(separator: " · ")).font(.caption).foregroundStyle(.secondary)
      Divider().padding(.vertical, 4)
      VStack(spacing: 3) {
        ForEach(run.isBench ? ["PC", "SP", "Tick"] : ["Tick"], id: \.self) { name in
          HStack(spacing: 4) {
            Text(name).foregroundStyle(.secondary)
            if let value = chipValue(name) { Text(value).monospacedDigit() } else { NoSignal() }
          }
          .font(.system(size: 11, design: .monospaced))
        }
      }
      Spacer(minLength: 0)
      Text(run.isBench ? L.mcuAlone : L.mcuInStep).font(.caption).foregroundStyle(.secondary)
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
  let run: RobotRun
  let live: RobotLive

  var body: some View {
    ScrollView {
      VStack(alignment: .leading, spacing: 20) {
        PeripheralInspector(peripheral: ui.selectedPeripheral, run: run, live: live)
        VStack(alignment: .leading, spacing: 8) {
          PanelHeader(title: L.mcuPhysicalContext) {
            Button("\(L.mcuOpenScene) ›") { ui.screen = .simulation }
              .buttonStyle(.link).help(L.mcuBack)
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
  let run: RobotRun
  @ObservedObject var live: RobotLive

  private func n(_ c: Channel, _ unit: String = "B") -> String? {
    (run.running || run.mcuTransfers > 0) ? "\(run.mcuRecording.count(c)) \(unit)" : nil
  }

  /// The bench's last answer; nil for a robot run, which reports no such state.
  private var state: BenchState? { run.isBench ? run.bench : nil }

  private func status(_ name: String) -> String? { state?.register(name).map(hex32) }

  var body: some View {
    let outputs = run.mcuOutputs(live.latest)
    VStack(alignment: .leading, spacing: 6) {
      PanelHeader(title: L.mcuPeripheralInspector) { Text(peripheral.title) }
      switch peripheral {
      case .usart2:
        KeyValueRow(key: "RX · CH6", value: n(.rx))
        KeyValueRow(key: "TX · CH7", value: n(.tx))
        KeyValueRow(
          key: L.mcuReportVersion,
          value: state.map { $0.version ? "64 B · CRC OK" : L.mcuReportPending })
        KeyValueRow(key: L.mcuReportReplies, value: state.map { String($0.replies) })
        KeyValueRow(key: "TLV 7", value: state.map { String($0.row.reports) })
        KeyValueRow(
          key: L.mcuReportRequests,
          value: state.flatMap { $0.moves ? $0.command : nil }.map {
            "\(Units.millimetresPerSecond($0[0])) mm/s · \(Units.radiansPerSecond($0[1])) rad/s"
          })
        KeyValueRow(key: L.mcuTick, value: outputs.ticks.map { String($0) })
        if run.isBench { KeyValueRow(key: "SR", value: status("usart2.sr")) }
      case .usart1:
        KeyValueRow(key: "TX", value: n(.console))
        KeyValueRow(key: L.mcuLastLine, value: run.mcuLog.last)
        if run.isBench { KeyValueRow(key: "SR", value: status("usart1.sr")) }
      case .spi2:
        KeyValueRow(key: L.mcuReportTransfers, value: n(.spi))
        KeyValueRow(key: "DRDY", value: n(.drdy, L.mcuReportEdges))
        // The bench reports the edges and bytes below, not a rate.
        if !run.isBench { KeyValueRow(key: L.mcuReportImuRate, value: nil) }
        if run.isBench {
          KeyValueRow(key: L.mcuReportImuBytes, value: state.map { "\($0.dataBytes) B" })
          KeyValueRow(key: "SR", value: status("spi2.sr"))
        }
      case .timers:
        KeyValueRow(key: "TIM2 CH3 · LED", value: run.liveLedPwmPct.map { String(format: "%.1f %%", $0) })
        KeyValueRow(key: "TIM3 · " + L.busLeft, value: outputs.duty.map { Units.percent($0[0]) + " %" })
        KeyValueRow(key: "TIM3 · " + L.busRight, value: outputs.duty.map { Units.percent($0[1]) + " %" })
      case .gpio:
        KeyValueRow(key: "PE9 · " + L.busLeft, value: n(.left, L.mcuReportEdges))
        KeyValueRow(key: "PE11 · " + L.busRight, value: n(.right, L.mcuReportEdges))
        KeyValueRow(key: "EXTI15 · DRDY", value: n(.drdy, L.mcuReportEdges))
        KeyValueRow(key: L.busButtons, value: state.map { _ in L.mcuNodeReleased })
        KeyValueRow(key: L.sensorBumper, value: bumperText(outputs.bumper))
      }
    }
  }
}

/// A small top view around the robot: the trail and the lidar echoes, from
/// the run's own position and scan. No contact marker: nothing reports one.
private struct PhysicalContext: View {
  let run: RobotRun

  var body: some View {
    ZStack {
      if let pose = run.livePose {
        // Read here: what a Canvas reads on its own has no view built again.
        let points = run.poseTrail, beams = run.scanBeams, geometry = run.geometry
        Canvas { g, size in
          let span = 3.0  // metres across the shorter side
          let s = min(size.width, size.height) / span
          let c = CGPoint(x: size.width / 2, y: size.height / 2)
          func map(_ x: Double, _ y: Double) -> CGPoint {
            CGPoint(x: c.x + (x - pose.x) * s, y: c.y - (y - pose.y) * s)
          }
          var trail = Path()
          for (i, q) in points.enumerated() {
            let m = map(q.x, q.y)
            if i == 0 { trail.move(to: m) } else { trail.addLine(to: m) }
          }
          g.stroke(trail, with: .color(Color.accentColor), style: StrokeStyle(lineWidth: 2.5, lineCap: .round, lineJoin: .round))
          for beam in beams where beam.distance > 0 {
            let m = map(beam.x, beam.y)
            g.fill(Path(ellipseIn: CGRect(x: m.x - 1.5, y: m.y - 1.5, width: 3, height: 3)), with: .color(Theme.linuxDomain))
          }
          if let robot = try? geometry.get() {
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
          Text(L.latestNoPosition).foregroundStyle(.secondary)
          NoSignal()
        }
      }
    }
    .frame(height: 200).frame(maxWidth: .infinity)
    .background(Theme.wellBackground, in: RoundedRectangle(cornerRadius: 10))
    .clipShape(RoundedRectangle(cornerRadius: 10))
    .accessibilityElement(children: .ignore)
    .accessibilityLabel(Text(L.mcuPhysicalContext))
    .accessibilityValue(Text(run.livePose.map { "X \(Units.metres($0.x)) m, Y \(Units.metres($0.y)) m" } ?? L.sensorValueNoSignal))
  }
}
