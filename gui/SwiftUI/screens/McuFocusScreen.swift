// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// MCU Focus: the same run seen through the STM32. Three columns: the CPU and
/// its peripherals, the bench diagram, the peripheral inspector with the
/// physical context. Only what the run delivers is real; the rest is "no
/// signal". The MCU bench (the STM32 alone) delivers the registers as well;
/// there, what belongs to Linux is "Not simulated". The USART1 log itself
/// stays in the Simulation screen's dock.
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

  private var waiting: String? {
    switch run.benchUntil {
    case .reply: L.benchWaitingReply
    case .imu: L.benchWaitingImu
    case nil: nil
    }
  }

  var body: some View {
    // `live` has the views of this screen built again with each sample.
    let card = run.mcuCard()
    return ScrollView {
      VStack(alignment: .leading, spacing: 18) {
        VStack(alignment: .leading, spacing: 6) {
          PanelHeader(title: card.title) { Text(run.running ? waiting ?? run.phase : "") }
          ForEach(card.rows) { KeyValueRow(key: $0.name, value: $0.value) }
        }
        if run.isBench { benchCommands }
        VStack(alignment: .leading, spacing: 6) {
          Text(L.mcuRegisters).font(.headline)
          if let registers = card.registers {
            ForEach(registers, id: \.name) { KeyValueRow(key: $0.name, value: $0.value) }
            Button("\(L.mcuAllRegisters) ›") { allRegisters = true }
              .buttonStyle(.link).help(L.mcuCoreRegisters)
              .popover(isPresented: $allRegisters, arrowEdge: .trailing) {
                AllRegisters(text: run.mcuRegisterText(.registers))
              }
          } else {
            Text(L.mcuNoRegisters).font(.callout).foregroundStyle(.secondary)
          }
        }
        OpenDetails(ui: ui, page: "processors", title: "\(L.inspectorFull)  ›")
        peripherals(card.counts)
        Menu(L.latestExport) { ExportButtons(run: run) }.fixedSize()
      }
      .padding(16)
    }
    .background(Theme.panel)
  }

  /// Every peripheral with its channels, each channel with its count.
  private func peripherals(_ counts: [String: String?]) -> some View {
    VStack(alignment: .leading, spacing: 6) {
      Text(L.mcuPeripherals).font(.headline)
      VStack(spacing: 1) {
        ForEach(ChannelList.shared.peripherals) { group in
          let peripheral = McuPeripheral(rawValue: group.id)!
          if let title = run.names.peripheral(group.id) {
            entry(McuSelection(peripheral: peripheral), title, counts[group.id])
          }
          ForEach(ChannelList.shared.channels(of: group.id)) { channel in
            if let title = run.names.listed(channel.id) {
              entry(
                McuSelection(peripheral: peripheral, channel: channel.id), title,
                .some(counts[channel.id] ?? nil))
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
  let text: String

  var body: some View {
    ScrollView {
      Text(text)
        .font(.system(.callout, design: .monospaced))
        .textSelection(.enabled)
        .padding(14)
    }
    .frame(width: 280, height: 460)
    .accessibilityLabel(Text(L.mcuRegisters))
  }
}

// MARK: - Centre: the bench diagram

private struct McuBench: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject var live: RobotLive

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
    let drawn = run.mcuDiagram(size: size)
    let left = drawn.nodes.filter(\.left)
    let right = drawn.nodes.filter { !$0.left }
    // The widths that leave the wires room for their values.
    let nodeW = drawn.fit?.side ?? 0
    let chipW = drawn.fit?.chip ?? 0
    let chipX = size.width / 2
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
      chip(drawn).frame(width: chipW, height: size.height - 16).position(x: chipX, y: size.height / 2)
      ForEach(Array(left.enumerated()), id: \.element.id) { i, node in
        card(node).frame(width: nodeW, height: node.fit?.height ?? 0).position(x: nodeW / 2, y: rowY(i, left.count))
      }
      ForEach(Array(right.enumerated()), id: \.element.id) { i, node in
        card(node).frame(width: nodeW, height: node.fit?.height ?? 0)
          .position(x: size.width - nodeW / 2, y: rowY(i, right.count))
      }
    }
  }

  private func line(_ g: inout GraphicsContext, _ node: McuDiagram.Node, from: Double, to: Double, y: Double) {
    let selected = node.peripheral == ui.mcuSelection.peripheral.rawValue
    var path = Path()
    path.move(to: CGPoint(x: from, y: y))
    path.addLine(to: CGPoint(x: to, y: y))
    g.stroke(
      path, with: .color(selected ? Color.accentColor : Color.secondary),
      // The lamp's wiring is not confirmed on the robot.
      style: StrokeStyle(lineWidth: selected ? 4 : 2, dash: node.id == "led" ? [3, 4] : []))
  }

  private func linkLabel(_ node: McuDiagram.Node) -> some View {
    VStack(spacing: 0) {
      if let link = node.fit?.link {
        written(link, weight: .semibold, design: .monospaced)
      }
      if let value = node.fit?.value {
        written(value, design: .monospaced).monospacedDigit()
          .foregroundStyle(node.value == nil ? Color.secondary : Color.primary)
      }
    }
    .multilineTextAlignment(.center)
    .background(Theme.wellBackground)
    .accessibilityHidden(true)
  }

  /// A text in the lines and size the library fitted it to.
  private func written(
    _ text: McuText, weight: Font.Weight = .regular, design: Font.Design = .default
  ) -> some View {
    Text(text.said).font(.system(size: text.size, weight: weight, design: design))
      .lineLimit(text.lines.count).fixedSize()
  }

  private func card(_ node: McuDiagram.Node) -> some View {
    let selected = node.peripheral == ui.mcuSelection.peripheral.rawValue
    return Button {
      if let p = McuPeripheral(rawValue: node.peripheral) { ui.mcuSelection = McuSelection(peripheral: p) }
    } label: {
      VStack(alignment: .leading, spacing: 0) {
        if let title = node.fit?.title { written(title, weight: .semibold) }
        if let subtitle = node.fit?.subtitle { written(subtitle).foregroundStyle(.secondary) }
      }
      .frame(maxWidth: .infinity, alignment: .leading).padding(.horizontal, 8)
      .frame(maxHeight: .infinity)
      .background(Theme.panel, in: RoundedRectangle(cornerRadius: 10))
      .overlay(
        RoundedRectangle(cornerRadius: 10)
          .strokeBorder(selected ? Color.accentColor : Theme.hairline, lineWidth: selected ? 2 : 1))
    }
    .buttonStyle(.plain)
    .help([node.title, node.subtitle].filter { !$0.isEmpty }.joined(separator: " · "))
    .accessibilityLabel(Text(node.spoken))
    .accessibilityValue(Text(node.value ?? L.sensorValueNoSignal))
    .accessibilityAddTraits(selected ? .isSelected : [])
  }

  private func chip(_ drawn: McuDiagram) -> some View {
    VStack(spacing: 6) {
      if let fit = drawn.fit {
        written(fit.name, weight: .bold)
        written(fit.line).foregroundStyle(.secondary)
        Divider().padding(.vertical, 4)
        VStack(spacing: 3) {
          ForEach(Array(fit.values.enumerated()), id: \.offset) { _, value in
            written(value, design: .monospaced).monospacedDigit()
          }
        }
        Spacer(minLength: 0)
        written(fit.phase).foregroundStyle(.secondary)
      }
    }
    .multilineTextAlignment(.center)
    .padding(.horizontal, 6).padding(.vertical, 14).frame(maxWidth: .infinity, maxHeight: .infinity)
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

  private var title: String {
    if let id = selection.channel { return run.names.title(id) ?? "" }
    return run.names.peripheral(selection.peripheral.rawValue) ?? ""
  }

  var body: some View {
    let rows = run.mcuDetail(selection.channel ?? selection.peripheral.rawValue)
    VStack(alignment: .leading, spacing: 6) {
      PanelHeader(title: L.mcuPeripheralInspector) { Text(title) }
      ForEach(rows, id: \.name) { KeyValueRow(key: $0.name, value: $0.value) }
    }
  }
}

/// The newest transfers of the chosen row's channels, newest first.
private struct LatestTransfers: View {
  let selection: McuSelection
  let run: RobotRun

  var body: some View {
    let lines = run.mcuLatest(selection.channel ?? selection.peripheral.rawValue)
    return VStack(alignment: .leading, spacing: 4) {
      PanelHeader(title: L.mcuLatestTitle) { EmptyView() }
      if lines.isEmpty {
        Text(run.hasAnalyzer ? L.mcuLatestWaiting : L.statusNotSimulated).font(.callout).foregroundStyle(.secondary)
      }
      ForEach(Array(lines.enumerated()), id: \.offset) { _, line in
        Text(line).font(.system(.subheadline, design: .monospaced))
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
