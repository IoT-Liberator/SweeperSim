// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// The look of the app's windows, kept in the app's defaults (the Linux and
/// Windows apps keep theirs in gui/shared/src/preferences.rs).
enum Appearance: String, CaseIterable, Identifiable {
  case system, light, dark
  var id: String { rawValue }
  static let key = "appearance"
  var title: String {
    switch self {
    case .system: L.menuSystem
    case .light: L.menuLight
    case .dark: L.menuDark
    }
  }
  @MainActor func apply() {
    NSApp.appearance =
      switch self {
      case .system: nil
      case .light: NSAppearance(named: .aqua)
      case .dark: NSAppearance(named: .darkAqua)
      }
  }
}

/// SweeperSim ▸ Settings… (⌘,).
struct AppSettingsView: View {
  @AppStorage(Appearance.key) private var appearance = Appearance.system

  var body: some View {
    Form {
      Picker(L.menuAppearance, selection: $appearance) {
        ForEach(Appearance.allCases) { Text($0.title).tag($0) }
      }
      .pickerStyle(.radioGroup)
    }
    .formStyle(.grouped)
    .frame(width: 360)
    .fixedSize()
    .focusedSceneValue(\.appSettingsFront, true)
    .onChange(of: appearance) { appearance.apply() }
  }
}
