// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The Physics screen: the run's physics graphs, under the time they span.
struct PhysicsScreen: View {
  let run: RobotRun
  @ObservedObject var state: PhysicsViewState

  var body: some View {
    VStack(spacing: 0) {
      HStack(spacing: 8) {
        Spacer(minLength: 4)
        TimeSpanMenu(span: $state.span, spans: PhysicsLayout.shared.spansMS)
        Text(L.physicsRapier).font(.caption).foregroundStyle(.secondary)
      }
      .padding(.horizontal, 10).frame(height: 34)
      Divider()
      PhysicsPanel(history: run.physics, cursor: $state.cursor, span: state.span)
    }
    .background(Theme.panel)
  }
}
