// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The layer toggles as chips: in one row where they fit, else in rows or a menu.
struct LayerChips: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  var body: some View {
    let groups = SceneLayerKind.groups.indices
    GlassEffectContainer(spacing: 6) {
      ViewThatFits(in: .horizontal) {
        HStack(spacing: 6) {
          ForEach(groups, id: \.self) { LayerToggles(ui: ui, run: run, groups: $0..<$0 + 1) }
        }
        .toggleStyle(ChipToggleStyle()).fixedSize()
        .padding(4).glassEffect(.regular, in: Capsule())
        VStack(alignment: .leading, spacing: 6) {
          ForEach(groups, id: \.self) { group in
            HStack(spacing: 6) { LayerToggles(ui: ui, run: run, groups: group..<group + 1) }
              .padding(4).glassEffect(.regular, in: Capsule())
          }
        }
        .toggleStyle(ChipToggleStyle()).fixedSize()
        Menu(L.layerGroup) { LayerToggles(ui: ui, run: run) }
          .menuStyle(.borderlessButton).fixedSize()
          .padding(.horizontal, 10).frame(minHeight: 32).glassEffect(.regular, in: Capsule())
      }
    }
    .accessibilityElement(children: .contain)
    .accessibilityLabel(Text(L.layerGroup))
  }
}

/// The scene's layers, as the chips over the scene and the menus offer them.
/// Always put on screen as a view: toggles taken from a function of one that is
/// not itself on screen keep showing their first state.
struct LayerToggles: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  var groups = SceneLayerKind.groups.indices

  var body: some View {
    ForEach(groups, id: \.self) { group($0) }
  }

  private func group(_ index: Int) -> some View {
    ForEach(SceneLayerKind.groups[index], id: \.self) { toggle($0) }
  }

  @ViewBuilder private func toggle(_ layer: SceneLayerKind) -> some View {
    switch layer {
    case .trail: Toggle(L.layerTrail, isOn: $ui.showTrail)
    case .mainBrush:
      let has = ui.brushControls?.main == true
      brush(L.layerMainBrush, $ui.showMainBrush, has, has ? "\(L.brushBand)\n\(L.brushEstimated)" : L.brushNoMain)
    case .sideBrush:
      let has = ui.brushControls?.side == true
      brush(L.layerSideBrush, $ui.showSideBrush, has, has ? "\(L.brushArcHelp)\n\(L.brushEstimated)" : L.brushNoSide)
    // A robot without a scanner has nothing to show there.
    case .lidar:
      if run.hasLidar { Toggle(L.layerLidar, isOn: $ui.showLidar) }
    case .cloud:
      if run.hasLidar {
        Toggle(L.layerCloud, isOn: $ui.showCloud)
          .help(L.layerCloudHelp).accessibilityHint(Text(L.layerCloudHelp))
      }
    case .robotMap:
      if run.tellsMap {
        Toggle(L.mapTitle, isOn: $ui.showRobotMap)
          .toggleStyle(ChipToggleStyle(tint: Theme.linuxDomain))
          .disabled(run.isBench)
          .help(run.isBench ? L.statusNotSimulated : "\(L.mapOverlayHelp)\n\(run.robotMap.words(running: run.running).alignment)")
      }
    case .contacts: Toggle(L.layerContacts, isOn: $ui.showContacts)
    case .zones:
      Toggle(L.layerZones, isOn: $ui.showZones)
        .disabled(ui.sceneFile?.segments.isEmpty != false)
    }
  }

  private func brush(_ title: String, _ on: Binding<Bool>, _ has: Bool, _ tip: String) -> some View {
    Toggle(title, isOn: on).disabled(!has).help(tip).accessibilityHint(Text(tip))
  }
}
