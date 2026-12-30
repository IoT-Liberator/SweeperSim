// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The map modes and the two windows, for the menu over the scene and the View
/// menu.
struct MapMenuItems: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @Environment(\.openWindow) private var openWindow

  var body: some View {
    if run.tellsMap {
      Picker(L.mapFloor, selection: $ui.mapMode) {
        ForEach(MapMode.allCases) { Text($0.title).tag($0) }
      }
      .pickerStyle(.inline)
      .disabled(run.isBench)
      Divider()
      Button(L.mapWindow) { openWindow(id: MapWindowID.map) }
        .disabled(run.isBench)
    }
    Button(L.mapScope) { openWindow(id: MapWindowID.scope) }
  }
}

enum MapWindowID {
  static let map = "map", scope = "scope"
}
