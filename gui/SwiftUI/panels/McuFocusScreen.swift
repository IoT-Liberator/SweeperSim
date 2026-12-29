// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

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

/// Counts per channel, from the traced transfers; nil without a source.
@MainActor private struct Volumes {
  let run: RobotRun
  private var traced: Bool { run.running || run.mcuTransfers > 0 }

  func count(_ c: Channel) -> Int? {
    let carried = ChannelList.carries(
      c, linux: run.hasBoard && !run.isBench, mcu: run.hasBoard, motor: run.motorController)
    return traced && carried ? run.mcuRecording.counted[c, default: 0] : nil
  }

  /// Bytes, or the edges of a line. With unrecorded spans in the run, a total
  /// is only a lower bound.
  func text(_ c: Channel) -> String? {
    guard let n = count(c) else { return nil }
    let text = c.level ? L.mcuNodeEdges(n: n) : "\(n) B"
    return run.traceGaps.isEmpty ? text : "≥ " + text
  }
}

struct McuFocusScreen: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  var body: some View {
    HStack(spacing: 0) {
      CpuColumn(ui: ui, run: run, live: run.robotLive).frame(width: 300)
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
  @ObservedObject var live: RobotLive

  @State private var allRegisters = false

  /// Whether the MCU is emulated from its flash image, with a chip to read.
  private var emulated: Bool { run.hasBoard && !run.localMCU }

  private var registers: [(String, String?)]? {
    guard run.isBench, let state = run.bench else { return nil }
    return ChannelList.shared.registers.map {
      ($0 == "xpsr" ? "xPSR" : $0.uppercased(), state.register($0).map(hex32))
    }
  }

  /// A row of the CPU card, named in data/channels.json.
  private func row(_ id: String) -> (String, String?) {
    let sample = live.latest
    switch id {
    case "engine": return (L.mcuEngine, emulated ? "Rust · Thumb-2" : L.settingsNativeLibrary)
    case "clock":
      return (L.mcuClock, emulated ? "\((run.bench?.hclk ?? 72_000_000) / 1_000_000) MHz" : nil)
    case "tick": return (L.mcuTick, run.mcuOutputs(live.latest).ticks.map { String($0) })
    case "flash": return (L.mcuFlash, emulated ? "256 KiB" : nil)
    case "ram": return (L.mcuRam, emulated ? "64 KiB" : nil)
    case "firmware": return (L.mcuFirmware, run.mcuFile)
    case "imu_rate": return (L.mcuReportImuRate, sample.flatMap { $0.imuHz > 0 ? "\($0.imuHz) Hz" : nil })
    case "rays": return (L.sensorLidar, sample.map { L.telemetryRays(n: Int($0.rays)) })
    case "encoder_left": return (run.board.encoder(left: true), sample.map { String($0.pulsesL) })
    case "encoder_right": return (run.board.encoder(left: false), sample.map { String($0.pulsesR) })
    default: preconditionFailure("data/channels.json names no CPU row: \(id)")
    }
  }

  /// A firmware library runs on this computer; no core is emulated.
  private var title: String {
    let core = run.robot.motion?.core ?? L.termMcu
    return emulated ? L.mcuEmulatedCore(core: core) : core
  }

  private var waiting: String? {
    switch run.benchUntil {
    case .reply: L.benchWaitingReply
    case .imu: L.benchWaitingImu
    case nil: nil
    }
  }

  var body: some View {
    ScrollView {
      VStack(alignment: .leading, spacing: 18) {
        VStack(alignment: .leading, spacing: 6) {
          PanelHeader(title: title) { Text(run.running ? waiting ?? run.phase : "") }
          ForEach(ChannelList.shared.cpu.filter { $0 != "rays" || run.hasLidar }, id: \.self) { id in
            let (name, value) = row(id)
            KeyValueRow(key: name, value: value)
          }
        }
        if run.isBench { benchCommands }
        VStack(alignment: .leading, spacing: 6) {
          Text(L.mcuRegisters).font(.headline)
          if let registers {
            ForEach(registers, id: \.0) { name, value in
              KeyValueRow(key: name, value: value)
            }
            Button("\(L.mcuAllRegisters) ›") { allRegisters = true }
              .buttonStyle(.link).help(L.mcuCoreRegisters)
              .popover(isPresented: $allRegisters, arrowEdge: .trailing) {
                if let state = run.bench { AllRegisters(state: state) }
              }
          } else {
            Text(L.mcuNoRegisters).font(.callout).foregroundStyle(.secondary)
          }
        }
        OpenInspector(ui: ui, page: "processors", title: "\(L.inspectorFull)  ›")
        peripherals
        Menu(L.latestExport) { ExportButtons(run: run) }.fixedSize()
      }
      .padding(16)
    }
    .background(Theme.panel)
  }

  /// Every peripheral with its channels, each channel with its count.
  private var peripherals: some View {
    let volumes = Volumes(run: run)
    return VStack(alignment: .leading, spacing: 6) {
      Text(L.mcuPeripherals).font(.headline)
      VStack(spacing: 1) {
        ForEach(ChannelList.shared.peripherals) { group in
          let peripheral = McuPeripheral(rawValue: group.id)!
          if let title = ChannelList.shared.title(of: group, run.board, lidar: run.hasLidar) {
            entry(McuSelection(peripheral: peripheral), title, nil)
          }
          ForEach(ChannelList.shared.channels(of: group.id)) { channel in
            if let title = channel.listed(run.board, lidar: run.hasLidar) {
              entry(
                McuSelection(peripheral: peripheral, channel: channel.id), title,
                .some(volumes.text(channel.channel)))
            }
          }
        }
      }
    }
  }

  /// A row of the list: a peripheral, or with `count` one of its channels.
  private func entry(_ row: McuSelection, _ title: String, _ count: String??) -> some View {
    let selected = ui.mcuSelection == row
    return Button {
      ui.mcuSelection = row
    } label: {
      HStack {
        Text(title).fontWeight(row.channel == nil || selected ? .semibold : .regular)
          .padding(.leading, row.channel == nil ? 0 : 12)
        Spacer()
        if let count {
          if let value = count {
            Text(value).font(.system(.callout, design: .monospaced)).monospacedDigit()
          } else {
            NoSignal().font(.callout)
          }
        }
      }
      .padding(.horizontal, 8).frame(height: 22).contentShape(Rectangle())
      .background(selected ? Color.accentColor.opacity(0.18) : .clear, in: RoundedRectangle(cornerRadius: 6))
    }
    .buttonStyle(.plain)
    .accessibilityAddTraits(selected ? .isSelected : [])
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
    let led = run.liveLedPwmPct.map { String(format: "%.1f %%", $0) }
    var encoders = L.sensorValueNoSignal, encoderName = L.mcuNodeEncoders, bumper = run.board["gpio"] ?? ""
    if case .success(let robot) = ui.geometry {
      let w = robot.wheels[0]
      let rate = w.sampleHz.map { String(format: "%.0f Hz", $0) }
      encoders = [L.sensorDetailPulsesPerTurn(n: Int(w.ticksPerRev.rounded())), rate].compactMap { $0 }.joined(separator: " · ")
      encoderName = [L.mcuNodeEncoders, L.sensorDetailPulsesPerTurn(n: Int(w.ticksPerRev.rounded())), rate].compactMap { $0 }.joined(separator: ", ")
      let threshold = L.mcuNodeThreshold(distance: String(format: "%g", robot.bumperTrigger * 1000))
      bumper = [run.board["gpio"], threshold].compactMap { $0 }.joined(separator: " · ")
    }
    let uart2 = v.text(.rx).flatMap { rx in v.text(.tx).map { rx + " ↓ " + $0 + " ↑" } }
    let bench = run.isBench ? run.bench : nil
    let outputs = run.mcuOutputs(live.latest)
    let duty = outputs.duty
    let linuxChip = run.robot.linux?.chip ?? L.termLinuxCpu
    // Ports, buses and timers are written only where the board names them.
    let board = run.board
    let link = board.fill(run.localMCU ? "{link}" : "{link} · {link_dma}") ?? ""
    let console = board["console"]
    let consoleTitle = console.map { L.mcuNodeConsole(port: $0) } ?? L.panelMcuConsole
    var all = [
      BenchNode(id: "allwinner-r16", side: .left, title: linuxChip,
        subtitle: run.isBench ? L.mcuBenchStandsIn
          : run.hasLinux ? board["linux_port"].map { L.mcuNodeLinuxCpu(port: $0) } ?? L.termLinuxCpu
          : board.fill("MMIO · {linux_port}") ?? "",
        link: link, value: uart2, peripheral: .usart2,
        accessibleName: L.mcuNodeLink(port: [linuxChip, board["link"]].compactMap { $0 }.joined(separator: ", "))),
      BenchNode(id: "usart1", side: .left, title: consoleTitle,
        subtitle: L.mcuNodeReadonly, link: console ?? "", value: v.text(.console),
        peripheral: .usart1, accessibleName: consoleTitle),
      BenchNode(id: "buttons", side: .left, title: L.mcuNodeButtons,
        subtitle: "\(L.keysStart) · \(L.keysDock) · \(L.keysSpot)", link: board.fill("{gpio} · A·B·C") ?? "",
        value: bench.map { _ in L.mcuNodeReleased }, peripheral: .gpio, accessibleName: L.mcuNodeButtons),
    ]
    // Only a board that is described says that there is a lamp.
    if let lamp = board["lamp"] {
      all.append(
        BenchNode(id: "led", side: .left, title: "LED · \(lamp)", subtitle: L.mcuUnconfirmed,
          link: "PWM", value: led, peripheral: .timers, dotted: true, note: L.mcuUnconfirmed,
          accessibleName: L.mcuNodeSpoken(node: "LED · \(lamp)", detail: L.mcuUnconfirmed)))
    }
    func motor(_ id: String, _ title: String, _ key: String, _ side: Int) -> BenchNode {
      let timer = board[key].map { "\($0) PWM" }
      return BenchNode(
        id: id, side: .right, title: title, subtitle: board[key].map { "\($0) · PWM" } ?? "",
        link: timer == nil ? "" : "PWM", value: duty.map { Units.percent($0[side]) + " %" },
        peripheral: .timers, accessibleName: timer.map { L.mcuNodeSpoken(node: title, detail: $0) } ?? title)
    }
    all += [
      BenchNode(id: "imu", side: .right, title: board.imuTitle, subtitle: board.fill("{imu} · DRDY") ?? "",
        link: board.fill("{imu} · DRDY") ?? "",
        value: v.text(.spi).flatMap { spi in v.text(.drdy).map { spi + " · " + $0 } }, peripheral: .spi2,
        accessibleName: L.mcuNodeSpoken(
          node: board.imuTitle, detail: [board["imu"], L.mcuNodeDataReady].compactMap { $0 }.joined(separator: ", "))),
      motor("left", L.mcuNodeLeftMotor, "left_motor", 0),
      motor("right", L.mcuNodeRightMotor, "right_motor", 1),
      BenchNode(id: "enc", side: .right, title: L.mcuNodeEncoders, subtitle: encoders,
        link: board["exti"] ?? "", value: v.count(.left).flatMap { left in v.count(.right).map { "L \(left) / R \($0)" } },
        peripheral: .gpio, accessibleName: encoderName),
      BenchNode(id: "bumper", side: .right, title: L.sensorBumper, subtitle: bumper,
        link: board["gpio"] ?? "", value: bumperText(outputs.bumper), peripheral: .gpio,
        accessibleName: L.mcuNodeSpoken(node: L.sensorBumper, detail: bumper)),
    ]
    return all
  }

  var body: some View {
    VStack(spacing: 0) {
      HStack {
        Text(run.isBench ? L.benchTitle : run.hasBoard ? L.statusModeBoard : L.settingsNativeLibrary).font(.headline)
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
    let selected = node.peripheral == ui.mcuSelection.peripheral
    var path = Path()
    path.move(to: CGPoint(x: from, y: y))
    path.addLine(to: CGPoint(x: to, y: y))
    g.stroke(
      path, with: .color(selected ? Color.accentColor : Color.secondary),
      style: StrokeStyle(lineWidth: selected ? 4 : 2, dash: node.dotted ? [3, 4] : []))
  }

  private func linkLabel(_ node: BenchNode) -> some View {
    VStack(spacing: 0) {
      if !node.link.isEmpty {
        Text(node.link).font(.system(size: 10, weight: .semibold, design: .monospaced))
      }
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
    let selected = node.peripheral == ui.mcuSelection.peripheral
    return Button {
      if let p = node.peripheral { ui.mcuSelection = McuSelection(peripheral: p) }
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
    .help([node.title, node.subtitle].filter { !$0.isEmpty }.joined(separator: " · "))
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
      Text([run.hasBoard ? run.robot.motion?.core : L.settingsNativeLibrary, run.board["clock"].map { "\($0) MHz" }]
        .compactMap { $0 }.joined(separator: " · ")).font(.caption).foregroundStyle(.secondary)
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

// MARK: - Right: inspector, latest transfers and physical context

private struct PeripheralColumn: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  let live: RobotLive

  var body: some View {
    ScrollView {
      VStack(alignment: .leading, spacing: 20) {
        PeripheralInspector(selection: ui.mcuSelection, run: run, live: live)
        LatestTransfers(selection: ui.mcuSelection, run: run)
        VStack(alignment: .leading, spacing: 8) {
          PanelHeader(title: L.mcuPhysicalContext) {
            Button("\(L.mcuOpenScene) ›") { ui.screen = .simulation }
              .buttonStyle(.link).help(L.mcuBack)
          }
          PhysicalContext(run: run, scene: ui.sceneFile)
        }
      }
      .padding(16)
    }
    .background(Theme.panel)
  }
}

private struct PeripheralInspector: View {
  let selection: McuSelection
  let run: RobotRun
  @ObservedObject var live: RobotLive

  /// The bench's last answer; nil for a robot run, which reports no such state.
  private var state: BenchState? { run.isBench ? run.bench : nil }

  @ViewBuilder private func status(_ name: String) -> some View {
    if run.isBench { KeyValueRow(key: "SR", value: state?.register(name).map(hex32)) }
  }

  private var title: String {
    let list = ChannelList.shared
    if let id = selection.channel { return list.channels.first { $0.id == id }?.title(run.board) ?? "" }
    return list.peripherals.first { $0.id == selection.peripheral.rawValue }?.title(run.board) ?? ""
  }

  var body: some View {
    let outputs = run.mcuOutputs(live.latest)
    let volumes = Volumes(run: run)
    VStack(alignment: .leading, spacing: 6) {
      PanelHeader(title: L.mcuPeripheralInspector) { Text(title) }
      switch selection.peripheral {
      case .usart2:
        KeyValueRow(key: ["RX", run.board["link_rx"]].compactMap { $0 }.joined(separator: " · "), value: volumes.text(.rx))
        KeyValueRow(key: ["TX", run.board["link_tx"]].compactMap { $0 }.joined(separator: " · "), value: volumes.text(.tx))
        KeyValueRow(
          key: L.mcuReportVersion,
          value: state.map { $0.version ? L.mcuReportReceived : L.mcuReportPending })
        KeyValueRow(key: L.mcuReportReplies, value: state.map { String($0.replies) })
        if run.board["link"] != nil {
          KeyValueRow(key: "TLV 7", value: state.map { String($0.row.reports) })
        }
        KeyValueRow(
          key: L.mcuReportRequests,
          value: state.flatMap { $0.moves ? $0.command : nil }.map {
            "\(Units.millimetresPerSecond($0[0])) mm/s · \(Units.radiansPerSecond($0[1])) rad/s"
          })
        KeyValueRow(key: L.mcuTick, value: outputs.ticks.map { String($0) })
        status("usart2.sr")
      case .usart1:
        KeyValueRow(key: "TX", value: volumes.text(.console))
        KeyValueRow(key: L.mcuLastLine, value: run.mcuLog.last)
        status("usart1.sr")
      case .spi2:
        KeyValueRow(key: L.mcuReportTransfers, value: volumes.text(.spi))
        KeyValueRow(key: "DRDY", value: volumes.text(.drdy))
        KeyValueRow(key: L.mcuReportImuRate, value: live.latest.flatMap { $0.imuHz > 0 ? "\($0.imuHz) Hz" : nil })
        KeyValueRow(key: L.mcuReportImuBytes, value: state.map { "\($0.dataBytes) B" })
        status("spi2.sr")
      case .timers:
        if let lamp = run.board["lamp"] {
          KeyValueRow(key: "\(lamp) · LED", value: run.liveLedPwmPct.map { String(format: "%.1f %%", $0) })
        }
        KeyValueRow(
          key: run.board["left_motor"].map { "\($0) · " + L.busLeft } ?? L.mcuNodeLeftMotor,
          value: outputs.duty.map { Units.percent($0[0]) + " %" })
        KeyValueRow(
          key: run.board["right_motor"].map { "\($0) · " + L.busRight } ?? L.mcuNodeRightMotor,
          value: outputs.duty.map { Units.percent($0[1]) + " %" })
      case .gpio:
        KeyValueRow(key: run.board.encoder(left: true), value: volumes.text(.left))
        KeyValueRow(key: run.board.encoder(left: false), value: volumes.text(.right))
        KeyValueRow(key: [run.board["ready"], "DRDY"].compactMap { $0 }.joined(separator: " · "), value: volumes.text(.drdy))
        KeyValueRow(key: L.busButtons, value: state.map { _ in L.mcuNodeReleased })
        KeyValueRow(key: L.sensorBumper, value: bumperText(outputs.bumper))
      case .linux:
        ForEach(ChannelList.shared.channels(of: selection.peripheral.rawValue)) { entry in
          if let title = entry.listed(run.board, lidar: run.hasLidar) {
            KeyValueRow(key: title, value: volumes.text(entry.channel))
          }
        }
      }
    }
  }
}

/// The newest transfers of the chosen row's channels, newest first.
private struct LatestTransfers: View {
  let selection: McuSelection
  let run: RobotRun
  private static let lines = 8

  var body: some View {
    let list = ChannelList.shared
    let entries = selection.channel.map { id in list.channels.filter { $0.id == id } }
      ?? list.channels(of: selection.peripheral.rawValue)
    var channels = [Channel]()
    for entry in entries where !channels.contains(entry.channel) { channels.append(entry.channel) }
    let recording = run.mcuRecording
    let newest = channels.flatMap { (recording.channels[$0] ?? []).suffix(Self.lines) }
      .sorted { ($0.tick, $0.id) > ($1.tick, $1.id) }.prefix(Self.lines)
    return VStack(alignment: .leading, spacing: 4) {
      PanelHeader(title: L.mcuLatestTitle) { EmptyView() }
      if newest.isEmpty {
        Text(L.mcuLatestWaiting).font(.callout).foregroundStyle(.secondary)
      }
      ForEach(Array(newest)) { t in
        Text(
          "\(Units.analyzerMilliseconds(t.tick)) ms  "
            + (channels.count > 1 ? t.channel.title(run.board) + "  " : "")
            + "\(hexByte[Int(t.a)]) \(t.channel.burst ? "\(t.b) B" : hexByte[Int(t.b)])"
        )
        .font(.system(size: 11, design: .monospaced))
      }
    }
    .textSelection(.enabled)
  }
}

/// The whole scene from above with the trail, the scanner's echoes and the
/// robot, from the run's own position and scan.
private struct PhysicalContext: View {
  let run: RobotRun
  let scene: SceneFile?
  /// The walls in metres, built once for a scene: its grid has many cells.
  @State private var walls = Path()

  var body: some View {
    // Read here: what a Canvas reads on its own has no view built again.
    let pose = run.livePose, points = run.poseTrail, beams = run.scanBeams, geometry = run.geometry
    let walls = walls
    let extent = scene.map { CGSize(width: Double($0.width) * $0.cell, height: Double($0.height) * $0.cell) }
    ZStack {
      if let extent {
        Canvas { g, size in
          let s = min((size.width - 8) / extent.width, (size.height - 8) / extent.height)
          let origin = CGPoint(x: (size.width - extent.width * s) / 2, y: (size.height + extent.height * s) / 2)
          func map(_ x: Double, _ y: Double) -> CGPoint { CGPoint(x: origin.x + x * s, y: origin.y - y * s) }
          g.fill(
            walls.applying(CGAffineTransform(a: s, b: 0, c: 0, d: -s, tx: origin.x, ty: origin.y)),
            with: .color(.secondary))
          var trail = Path()
          for (i, q) in points.enumerated() {
            let m = map(q.x, q.y)
            if i == 0 { trail.move(to: m) } else { trail.addLine(to: m) }
          }
          g.stroke(trail, with: .color(Color.accentColor), style: StrokeStyle(lineWidth: 1.5, lineCap: .round, lineJoin: .round))
          for beam in beams where beam.distance > 0 {
            let m = map(beam.x, beam.y)
            g.fill(Path(ellipseIn: CGRect(x: m.x - 1, y: m.y - 1, width: 2, height: 2)), with: .color(Theme.linuxDomain))
          }
          if let pose, let robot = try? geometry.get() {
            let r = max(robot.radius * s, 3), centre = robot.shellCentre(x: pose.x, y: pose.y, yaw: pose.yaw)
            let c = map(centre.x, centre.y)
            let shell = Path(ellipseIn: CGRect(x: c.x - r, y: c.y - r, width: 2 * r, height: 2 * r))
            g.fill(shell, with: .color(Theme.panel))
            g.stroke(shell, with: .color(.primary), lineWidth: 1.5)
            var heading = Path()
            heading.move(to: c)
            heading.addLine(to: CGPoint(x: c.x + cos(pose.yaw) * r * 1.6, y: c.y - sin(pose.yaw) * r * 1.6))
            g.stroke(heading, with: .color(.primary), lineWidth: 1.5)
          }
        }
      } else {
        NoSignal()
      }
    }
    .frame(height: 200).frame(maxWidth: .infinity)
    .background(Theme.wellBackground, in: RoundedRectangle(cornerRadius: 10))
    .clipShape(RoundedRectangle(cornerRadius: 10))
    .task(id: scene?.source) {
      guard let scene else { return }
      self.walls = await Task.detached { [grid = scene.grid, width = scene.width, cell = scene.cell] in
        wallPath(grid: grid, width: width, cell: cell)
      }.value
    }
    .accessibilityElement(children: .ignore)
    .accessibilityLabel(Text(L.mcuPhysicalContext))
    .accessibilityValue(Text(run.livePose.map { "X \(Units.metres($0.x)) m, Y \(Units.metres($0.y)) m" } ?? L.sensorValueNoSignal))
  }
}

/// The wall cells of a scene's grid, a rectangle for each run of them in a row.
private func wallPath(grid: String, width: Int, cell: Double) -> Path {
  var path = Path()
  var start: Int?
  for (i, byte) in grid.utf8.enumerated() {
    let column = i % width
    if byte == UInt8(ascii: "#") { start = start ?? column }
    let ends = column == width - 1 || byte != UInt8(ascii: "#")
    if ends, let from = start {
      let to = byte == UInt8(ascii: "#") ? column + 1 : column
      path.addRect(CGRect(
        x: Double(from) * cell, y: Double(i / width) * cell, width: Double(to - from) * cell, height: cell))
      start = nil
    }
  }
  return path
}
