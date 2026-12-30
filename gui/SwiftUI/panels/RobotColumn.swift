// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The right column of every screen but MCU Focus: the robot twin, the physical
/// buttons and the telemetry; beside 3D Model and Physics, the joint positions too.
struct RobotColumn: View {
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
      running: run.running, sample: live.latest, bench: run.isBench ? run.bench : nil, drdy: run.imuReads,
      recordWhole: run.traceGaps.isEmpty, imuBus: run.board["imu"], dataReady: run.dataReadyNamed,
      lidar: run.hasLidar)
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
        OpenDetails(ui: ui, page: "motors", title: "\(L.inspectorFull)  ›")
        if ui.screen.showsJoints { JointPositions(history: run.physics, view: ui.physics, lidar: run.hasLidar) }
      }
      .padding(16)
    }
  }
}

/// A button that opens the details window at a page.
struct OpenDetails: View {
  let ui: RobotUI
  let page: String
  let title: String
  @Environment(\.openWindow) private var openWindow

  var body: some View {
    Button(title) {
      ui.detailsPage = page
      openWindow(id: DetailsWindow.id)
    }
  }
}

struct PhysicalButtons: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  private var enabled: Bool { run.running && !run.paused }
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
                Text(button.title).lineLimit(1)
              }
              .frame(maxWidth: .infinity)
            }
            .buttonStyle(.bordered).controlSize(.regular)
            .disabled(!enabled)
            .help(
              enabled
                ? L.cmdTip(action: L.keysPress(key: button.key, label: button.title), shortcut: button.command.label)
                : L.keysHelp)
            .accessibilityLabel(Text(L.keysButton(label: button.title, key: button.key)))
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

  /// The most a setpoint can ask, m/s and rad/s: the description's, or the usual where it tells none.
  private var limits: [Double] { (try? run.geometry.get())?.driveLimits ?? [0.3, 1.5] }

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
      slider(L.benchForward, $forward, -limits[0] * 1000...limits[0] * 1000, 10, "\(Int(forward)) mm/s")
      slider(L.benchTurn, $turn, -limits[1]...limits[1], 0.05, Units.radiansPerSecond(turn) + " rad/s")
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
    // The keys a number field needs are not the menu's while the form is open.
    .focusedSceneValue(\.poseFormOpen, placing ? true : nil)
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
