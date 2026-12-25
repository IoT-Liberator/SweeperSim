// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The bottom dock: the two consoles and the logic analyzer side by side, or
/// as three tabs when the window is too narrow or too low for that.
struct DockView: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  private enum Tab: String, CaseIterable, Identifiable {
    case linux, mcu, analyzer
    var id: String { rawValue }
    @MainActor func title(_ run: RobotRun) -> String {
      switch self {
      case .linux: run.hasLinux || run.isBench || run.hasBoard ? L.panelLinuxConsole : L.panelFirmwareConsole
      case .mcu: run.hasBoard ? L.panelMcuConsole : L.termMcu
      case .analyzer: run.motorController ? L.analyzerTitle : L.screenPhysics
      }
    }
  }
  @State private var tab = Tab.analyzer

  var body: some View {
    GeometryReader { geometry in
      let compact = geometry.size.width < 880 || geometry.size.height < 190
      Group {
        if compact {
          VStack(spacing: 0) {
            Picker(L.panelDock, selection: $tab) {
              ForEach(Tab.allCases.filter { $0 != .mcu || run.motorController }) { t in Text(t.title(run)).tag(t) }
            }
            .pickerStyle(.segmented).labelsHidden().padding(6)
            switch tab {
            case .linux: LinuxConsolePanel(run: run)
            case .mcu: if run.motorController { McuConsolePanel(run: run) } else { LinuxConsolePanel(run: run) }
            case .analyzer: AnalyzerPanel(ui: ui, run: run, state: ui.analyzer)
            }
          }
        } else {
          let console = min(340, max(230, geometry.size.width * 0.23))
          HStack(spacing: 0) {
            LinuxConsolePanel(run: run).frame(width: console)
            Divider()
            if run.motorController {
              McuConsolePanel(run: run).frame(width: console)
              Divider()
            }
            AnalyzerPanel(ui: ui, run: run, state: ui.analyzer)
          }
        }
      }
      .onChange(of: !compact || tab == .analyzer, initial: true) { _, visible in
        ui.analyzerVisible = visible
      }
    }
    .background(Theme.panel)
  }
}
