import SwiftUI

/// The bottom dock: the two consoles and the logic analyzer side by side, or
/// as three tabs when the window is too narrow or too low for that.
struct DockView: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  private enum Tab: String, CaseIterable, Identifiable {
    case linux, mcu, analyzer
    var id: String { rawValue }
    @MainActor func title(_ run: LinuxRun) -> String {
      switch self {
      case .linux: run.hasLinux ? String(localized: "Linux UART0") : (run.hasBoard ? "AP UART0" : "SIL")
      case .mcu: run.hasBoard ? String(localized: "STM32 USART1") : Strings.mcu
      case .analyzer: String(localized: "Logic analyzer")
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
            Picker("Dock", selection: $tab) {
              ForEach(Tab.allCases.filter { $0 != .mcu || run.robot == .s50 }) { t in Text(t.title(run)).tag(t) }
            }
            .pickerStyle(.segmented).labelsHidden().padding(6)
            switch tab {
            case .linux: LinuxConsolePanel(run: run)
            case .mcu: McuConsolePanel(run: run)
            case .analyzer: AnalyzerPanel(ui: ui, run: run, state: ui.analyzer)
            }
          }
        } else {
          let console = min(340, max(230, geometry.size.width * 0.23))
          HStack(spacing: 0) {
            LinuxConsolePanel(run: run).frame(width: console)
            Divider()
            if run.robot == .s50 {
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
