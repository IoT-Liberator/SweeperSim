// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The map the robot's own application builds, in its own frame, with the
/// state line under it. The button beside the title opens the comparison
/// with the scene.
struct RobotMapInset: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @State private var comparing = false

  var body: some View {
    VStack(alignment: .leading, spacing: 6) {
      HStack(spacing: 6) {
        Text(L.mapTitle).font(.callout.weight(.semibold))
        Text(L.mapSlam).font(.caption2.weight(.bold))
          .padding(.horizontal, 5).padding(.vertical, 1)
          .overlay(Capsule().strokeBorder(Color.secondary))
        Spacer(minLength: 8)
        Button {
          comparing = true
        } label: {
          Image(systemName: "rectangle.split.3x1")
            .frame(width: 20, height: 20).contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .help(L.mapCompare)
        .accessibilityLabel(Text(L.mapCompare))
        .disabled(run.isBench)
        Button {
          ui.mapInsetExpanded.toggle()
        } label: {
          Image(systemName: ui.mapInsetExpanded ? "chevron.down" : "chevron.up")
            .frame(width: 20, height: 20).contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .help(ui.mapInsetExpanded ? L.mapHide : L.mapShow)
        .accessibilityLabel(Text(ui.mapInsetExpanded ? L.mapHide : L.mapShow))
      }
      if ui.mapInsetExpanded {
        let map = run.robotMap
        if let state = run.isBench ? L.statusNotSimulated : RobotMapText.state(map, running: run.running) {
          HStack(spacing: 6) {
            Image(systemName: "map")
            Text(state).fixedSize(horizontal: false, vertical: true)
          }
          .font(.callout).foregroundStyle(.secondary)
          .frame(maxWidth: .infinity, minHeight: 64)
        } else {
          RobotMapPicture(map: map)
            .frame(height: 150)
            .accessibilityElement()
            .accessibilityLabel(Text(RobotMapText.description(map, running: run.running)))
            .accessibilityAddTraits(.isImage)
          Text(RobotMapText.line(map, running: run.running))
            .font(.caption).foregroundStyle(.secondary).monospacedDigit()
            .lineLimit(2).fixedSize(horizontal: false, vertical: true)
        }
      }
    }
    .padding(10).frame(width: 250)
    .glassEffect(.regular, in: RoundedRectangle(cornerRadius: 14))
    .help(L.mapHelp)
    .sheet(isPresented: $comparing) {
      RobotMapComparison(run: run, sceneFile: ui.sceneFile).id(ui.sceneFile?.comparison.id)
    }
  }
}
