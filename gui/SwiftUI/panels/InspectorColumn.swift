// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The right column of every screen but MCU Focus: the robot twin, the physical
/// buttons and the telemetry; beside 3D Model and Physics, the joint positions too.
struct InspectorColumn: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject private var live: RobotLive

  init(ui: RobotUI, run: RobotRun) {
    self.ui = ui
    self.run = run
    live = run.robotLive
  }

  var body: some View {
    let readings = RobotReadings(
      running: run.running, sample: live.latest, pose: live.latest == nil || run.isBench ? run.livePose : nil,
      scanner: run.scanner,
      rays: run.scanBeamCount, drdy: run.imuReads,
      bench: run.isBench ? run.bench : nil, imuBus: run.motorController ? "SPI2" : nil, lidar: run.hasLidar)
    ScrollView {
      VStack(alignment: .leading, spacing: 20) {
        RobotTwinSection(title: "\(run.robot.title)  ·  \(run.phase)", robot: ui.geometry, readings: readings)
        // The bench has no panel keys to press; it has the drive setpoints.
        if run.isBench {
          BenchDrive(run: run)
        } else {
          PhysicalButtons(ui: ui, run: run)
        }
        if !run.commands.isEmpty { PhoneCommandMenu(run: run) }
        Telemetry(tiles: readings.tiles)
        OpenInspector(ui: ui, page: "motors", title: "\(L.inspectorFull)  ›")
        if ui.screen.showsJoints { JointPositions(history: run.physics, view: ui.physics, lidar: run.hasLidar) }
      }
      .padding(16)
    }
  }
}

/// A button that opens the inspector's window at a page.
struct OpenInspector: View {
  let ui: RobotUI
  let page: String
  let title: String
  @Environment(\.openWindow) private var openWindow

  var body: some View {
    Button(title) {
      ui.inspectorPage = page
      openWindow(id: InspectorWindow.id)
    }
  }
}

struct PhysicalButtons: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  private var enabled: Bool { run.running && !run.paused }
  private func label(_ button: PanelKey) -> String {
    switch button.id {
    case "start": L.keysStart
    case "dock": L.keysDock
    default: L.keysSpot
    }
  }
  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: run.robot.engine?.keysTitle ?? L.keysTitle) { EmptyView() }
      HStack(spacing: 8) {
          ForEach(run.panelKeys, id: \.id) { button in
            Button {
              run.sendRobotKey(button.key)
            } label: {
              HStack(spacing: 6) {
                Text(button.key).font(.caption.weight(.bold)).foregroundStyle(.secondary)
                  .frame(width: 18, height: 18)
                  .overlay(RoundedRectangle(cornerRadius: 4).strokeBorder(Color.secondary))
                Text(label(button)).lineLimit(1)
              }
              .frame(maxWidth: .infinity)
            }
            .buttonStyle(.bordered).controlSize(.regular)
            .disabled(!enabled)
            .help(enabled ? L.keysPress(key: button.key, label: label(button)) : L.keysHelp)
            .accessibilityLabel(Text(L.keysButton(label: label(button), key: button.key)))
          }
        }
    }
  }
}

/// The commands of the robot's phone app: a drop-down, so that none is taken
/// for a physical button.
struct PhoneCommandMenu: View {
  let run: RobotRun

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: L.commandsTitle) { EmptyView() }
      Menu(L.commandsChoose) {
        ForEach(run.commands) { command in
          Button(L.engine(command.title, [:]) ?? command.title) { run.sendCommand(command.id) }
        }
      }
      .fixedSize()
      .disabled(!run.running || run.paused)
    }
  }
}

/// The MCU bench's setpoints and the robot's place in the scene.
struct BenchDrive: View {
  let run: RobotRun
  @State private var forward = 0.0
  @State private var turn = 0.0
  @State private var placing = false
  @State private var x = 0.0
  @State private var y = 0.0
  @State private var heading = 0.0

  private func slider(
    _ title: String, _ value: Binding<Double>, _ range: ClosedRange<Double>, _ step: Double, _ text: String
  ) -> some View {
    VStack(alignment: .leading, spacing: 2) {
      HStack {
        Text(title)
        Spacer()
        Text(text).monospacedDigit().foregroundStyle(.secondary)
      }
      .font(.caption)
      Slider(value: value, in: range, step: step)
        .accessibilityLabel(Text(title)).accessibilityValue(Text(text))
    }
  }

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: L.benchTitle) { EmptyView() }
      slider(L.benchForward, $forward, -300...300, 10, "\(Int(forward)) mm/s")
      slider(L.benchTurn, $turn, -1.5...1.5, 0.05, Units.radiansPerSecond(turn) + " rad/s")
      HStack(spacing: 8) {
        Button(L.benchDrive) { run.driveBench(forward / 1000, turn) }
          .buttonStyle(.borderedProminent)
        Button(L.benchBrake) {
          forward = 0
          turn = 0
          run.driveBench(0, 0)
        }
        Spacer()
        Button(L.benchPose) {
          if let pose = run.livePose {
            x = pose.x
            y = pose.y
            // To the field's one decimal; adding zero drops a minus before it.
            heading = (Units.wrappedDegrees(pose.yaw) * 10).rounded() / 10 + 0.0
          }
          placing = true
        }
        .disabled(!run.benchCanPlace)
        .popover(isPresented: $placing, arrowEdge: .bottom) { form }
      }
      .disabled(!run.running || run.bench == nil)
    }
  }

  private var form: some View {
    Form {
      TextField(L.benchX, value: $x, format: .number.precision(.fractionLength(0...3)))
      TextField(L.benchY, value: $y, format: .number.precision(.fractionLength(0...3)))
      TextField(L.benchHeading, value: $heading, format: .number.precision(.fractionLength(0...1)))
      HStack {
        Spacer()
        Button(L.benchPlace) {
          run.placeBench(at: [x, y, heading * .pi / 180])
          placing = false
        }
        .keyboardShortcut(.defaultAction)
      }
    }
    .padding(14).frame(width: 220)
  }
}

struct Telemetry: View {
  let tiles: [TelemetryTile]

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: L.telemetryTitle) { EmptyView() }
      TileGrid(minimum: 118, spacing: 8) {
        ForEach(tiles) { tile in
          VStack(alignment: .leading, spacing: 3) {
            Text(tile.title).font(.caption).foregroundStyle(.secondary).lineLimit(1)
            Group {
              if let value = tile.value {
                Text(value).font(.system(size: 15, weight: .semibold, design: .monospaced))
                  .monospacedDigit().lineLimit(value.count > 15 ? 2 : 1).minimumScaleFactor(0.7)
              } else {
                Text(tile.unavailable).font(.system(size: 13, design: .monospaced))
                  .foregroundStyle(.secondary)
              }
            }
            Text(tile.note).font(.caption2).foregroundStyle(.secondary).lineLimit(1).minimumScaleFactor(0.8)
          }
          .frame(maxWidth: .infinity, alignment: .leading)
          .padding(10)
          .background(Color(nsColor: .quaternarySystemFill), in: RoundedRectangle(cornerRadius: 10))
          .help(tile.help ?? tile.accessible)
          .accessibilityElement(children: .ignore)
          .accessibilityLabel(Text(tile.title))
          .accessibilityValue(Text(tile.accessible))
          .accessibilityHint(Text(tile.help ?? ""))
          .accessibilityAddTraits(.updatesFrequently)
        }
      }
    }
  }
}

/// As many columns of at least `minimum` as fit. The tiles of a last row that
/// is not full share its width, so that no place in the grid stays empty.
struct TileGrid: Layout {
  let minimum, spacing: CGFloat

  private func frames(width: CGFloat, _ subviews: Subviews) -> [CGRect] {
    let columns = max(1, Int((width + spacing) / (minimum + spacing)))
    var frames = [CGRect](), y: CGFloat = 0
    for start in stride(from: 0, to: subviews.count, by: columns) {
      let row = start..<min(start + columns, subviews.count)
      let each = (width - spacing * CGFloat(row.count - 1)) / CGFloat(row.count)
      let proposal = ProposedViewSize(width: each, height: nil)
      let height = row.map { subviews[$0].sizeThatFits(proposal).height }.max() ?? 0
      for (i, _) in row.enumerated() {
        frames.append(CGRect(x: CGFloat(i) * (each + spacing), y: y, width: each, height: height))
      }
      y += height + spacing
    }
    return frames
  }

  func sizeThatFits(proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) -> CGSize {
    let width = proposal.replacingUnspecifiedDimensions().width
    return CGSize(width: width, height: frames(width: width, subviews).last?.maxY ?? 0)
  }

  func placeSubviews(in bounds: CGRect, proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) {
    for (subview, frame) in zip(subviews, frames(width: bounds.width, subviews)) {
      subview.place(
        at: CGPoint(x: bounds.minX + frame.minX, y: bounds.minY + frame.minY),
        proposal: ProposedViewSize(frame.size))
    }
  }
}
