// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The right column's section beside 3D Model and Physics: where each joint
/// stands at the Physics screen's cursor, the text equivalent of the 3D view.
struct JointPositions: View {
  let run: RobotRun
  @ObservedObject var history: PhysicsHistory
  @ObservedObject var view: PhysicsViewState
  let lidar: Bool

  var body: some View {
    VStack(alignment: .leading, spacing: 6) {
      PanelHeader(title: L.inspectorPageChassis) { EmptyView() }
      if let s = view.cursor.flatMap(history.sample(at:)) ?? history.latest {
        let joints = run.joints(at: s.ticks, lidar: lidar)
        VStack(alignment: .leading, spacing: 2) {
          Text("T+\(Units.fixed(Double(s.ticks) / 72_000_000, 4)) s")
          Text(held)
        }
        .foregroundStyle(.secondary)
        ForEach(joints.single, id: \.label) { row($0.label, [$0.value]) }
        row("", [L.inspectorLabelLeft, L.inspectorLabelRight]).foregroundStyle(.secondary)
        ForEach(joints.paired, id: \.label) { row($0.label, [$0.value, $0.right ?? ""]) }
      } else {
        NoSignal()
      }
    }
    .font(.caption.monospacedDigit())
  }

  /// How much of the run the physics holds, and what of it was lost.
  private var held: String {
    var parts = [
      L.physicsSamples(n: history.count), L.physicsSamplesLost(n: Int(clamping: history.dropped)),
    ]
    if history.eventsLost > 0 { parts.append(L.inspectorEventsLost(n: Int(clamping: history.eventsLost))) }
    return parts.joined(separator: "   ")
  }

  /// A label and its values in places of their own, so that none moves.
  private func row(_ label: String, _ values: [String]) -> some View {
    HStack(spacing: 8) {
      Text(label).foregroundStyle(.secondary).frame(width: 118, alignment: .leading)
      ForEach(values.indices, id: \.self) { i in
        Text(values[i]).frame(maxWidth: .infinity, alignment: .trailing)
      }
    }
    .lineLimit(1)
    .accessibilityElement(children: .combine)
  }
}
