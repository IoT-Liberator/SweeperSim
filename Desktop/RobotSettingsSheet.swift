// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The robot's images and firmware: what the old left column offered. It is
/// reached from the title menu and from the Simulation menu.
struct RobotSettingsSheet: View {
  @ObservedObject var run: LinuxRun
  @Environment(\.dismiss) private var dismiss

  private enum L {
    static let title = String(localized: "Image and Firmware")
    static let execution = String(localized: "Execution")
    static let done = String(localized: "Done")
    static let mapSaving = String(localized: "Map saving")
    static let mapSavingNote = String(
      localized: "The robot keeps its map and divides it into rooms after a full cleaning that ends on the dock.")
    static let locked = String(localized: "The images cannot change while a simulation is running. Stop it first.")
  }

  var body: some View {
    VStack(alignment: .leading, spacing: 14) {
      Text(L.title).font(.title2.bold())
      Text(run.robot.title).foregroundStyle(.secondary)
      Group {
        Picker(L.execution, selection: $run.executionMode) {
          ForEach(run.robot == .s50 ? RobotExecutionMode.allCases : [.sil]) { mode in Text(mode.title).tag(mode) }
        }
        .pickerStyle(.segmented)
        RobotImageFields(run: run)
          .frame(maxWidth: .infinity, alignment: .leading)
        if run.hasLinux {
          Toggle(L.mapSaving, isOn: $run.mapSaving)
          Text(L.mapSavingNote).font(.caption).foregroundStyle(.secondary)
            .fixedSize(horizontal: false, vertical: true)
        }
      }
      .disabled(run.running)
      if run.running {
        Label(L.locked, systemImage: "lock").foregroundStyle(.secondary)
      }
      HStack {
        Spacer()
        Button(L.done) { dismiss() }.keyboardShortcut(.defaultAction)
      }
    }
    .padding(20).frame(width: 480)
  }
}
