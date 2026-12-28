// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The bottom dock: the consoles and, for a run that has one, the logic
/// analyzer side by side, or as tabs when the window is too narrow or too low
/// for that.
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
      case .analyzer: L.analyzerTitle
      }
    }
  }
  @State private var tab = Tab.analyzer

  /// The panels this run has.
  private var tabs: [Tab] {
    Tab.allCases.filter { ($0 != .mcu || run.motorController) && ($0 != .analyzer || run.hasMCUViews) }
  }
  /// The chosen tab, or the first one where the run does not have that.
  private var shown: Tab { tabs.contains(tab) ? tab : .linux }

  var body: some View {
    GeometryReader { geometry in
      let compact = geometry.size.width < 880 || geometry.size.height < 190
      Group {
        if compact {
          VStack(spacing: 0) {
            if tabs.count > 1 {
              Picker(L.panelDock, selection: Binding(get: { shown }, set: { tab = $0 })) {
                ForEach(tabs) { t in Text(t.title(run)).tag(t) }
              }
              .pickerStyle(.segmented).labelsHidden().padding(6)
            }
            switch shown {
            case .linux: LinuxConsolePanel(run: run)
            case .mcu: McuConsolePanel(run: run)
            case .analyzer: AnalyzerPanel(ui: ui, run: run, state: ui.analyzer)
            }
          }
        } else {
          // The analyzer takes what the consoles leave; without it they share the dock.
          let console = run.hasMCUViews ? min(340, max(230, geometry.size.width * 0.23)) : nil
          HStack(spacing: 0) {
            LinuxConsolePanel(run: run).frame(width: console)
            if run.motorController {
              Divider()
              McuConsolePanel(run: run).frame(width: console)
            }
            if run.hasMCUViews {
              Divider()
              AnalyzerPanel(ui: ui, run: run, state: ui.analyzer)
            }
          }
        }
      }
      .onChange(of: run.hasMCUViews && (!compact || tab == .analyzer), initial: true) { _, visible in
        ui.analyzerVisible = visible
      }
    }
    .background(Theme.panel)
  }
}
