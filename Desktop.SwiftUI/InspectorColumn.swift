// SPDX-License-Identifier: Apache-2.0
import SwiftUI

private enum L {
  static let buttons = String(localized: "Physical buttons")
  static let telemetry = String(localized: "Telemetry")
  static let buttonDisabled = String(localized: "Buttons work while a simulation is running and not paused.")
  static func tip(_ label: String, _ key: String) -> String {
    String(localized: "Press button \(key): \(label)")
  }
}

/// The right column: the robot twin, the physical buttons and the telemetry.
struct InspectorColumn: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun
  @ObservedObject private var live: RobotLive

  init(ui: RobotUI, run: LinuxRun) {
    self.ui = ui
    self.run = run
    live = run.robotLive
  }

  var body: some View {
    let readings = RobotReadings(
      running: run.running, sample: live.latest, pose: run.livePose, scanner: run.scanner,
      rays: run.scanBeams.count,
      // A total is only true if the run was recorded throughout.
      drdy: run.traceGaps.isEmpty ? run.mcuRecording.count(.drdy) : 0)
    ScrollView {
      VStack(alignment: .leading, spacing: 20) {
        if run.robot == .s50 { RobotTwinSection(robot: ui.robot, readings: readings) }
        PhysicalButtons(ui: ui, run: run)
        Telemetry(tiles: readings.tiles)
      }
      .padding(16)
    }
  }
}

struct PhysicalButtons: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  private var enabled: Bool { run.running && !run.paused }
  private var buttons: [RobotDescription.PhysicalButton] {
    if run.robot == .s50 { return (try? ui.robot.get().physicalButtons) ?? [] }
    // The SIL keys are logical inputs. No S50 switch or pin mapping applies.
    return [("A", "Start"), ("B", "Dock"), ("C", "Spot")].map {
      .init(id: $0.0, label: $0.1, key: $0.0, domain: "sil")
    }
  }

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: run.hasBoard ? L.buttons : String(localized: "SIL keys")) { EmptyView() }
      if !buttons.isEmpty {
        HStack(spacing: 8) {
          ForEach(buttons, id: \.id) { button in
            Button {
              run.sendRobotKey(button.key)
            } label: {
              HStack(spacing: 6) {
                Text(button.key).font(.caption.weight(.bold)).foregroundStyle(.secondary)
                  .frame(width: 18, height: 18)
                  .overlay(RoundedRectangle(cornerRadius: 4).strokeBorder(Color.secondary))
                Text(button.label).lineLimit(1)
              }
              .frame(maxWidth: .infinity)
            }
            .buttonStyle(.bordered).controlSize(.regular)
            .disabled(!enabled)
            .help(enabled ? L.tip(button.label, button.key) : L.buttonDisabled)
            .accessibilityLabel(Text("\(button.label), button \(button.key)"))
          }
        }
      }
    }
  }
}

struct Telemetry: View {
  let tiles: [TelemetryTile]

  var body: some View {
    VStack(alignment: .leading, spacing: 8) {
      PanelHeader(title: L.telemetry) { EmptyView() }
      LazyVGrid(columns: [GridItem(.adaptive(minimum: 118), spacing: 8)], spacing: 8) {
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
