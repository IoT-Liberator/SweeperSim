// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The window of the run's details, a page at a time, as Linux and Windows
/// have it.
struct DetailsWindow: View {
  static let id = "inspector"
  @ObservedObject var ui: RobotUI
  /// Where the joints' history stands; the end follows the run.
  @State private var position = 1.0
  @State private var power = PowerFollower()
  @State private var text = ""

  static func title(_ page: String) -> String {
    switch page {
    case "chassis": L.inspectorPageChassis
    case "motors": L.inspectorPageMotors
    case "imu": L.inspectorPageImu
    case "sensors": L.inspectorPageSensors
    case "processors": L.inspectorPageProcessors
    default: L.inspectorPagePower
    }
  }

  var body: some View {
    VStack(alignment: .leading, spacing: 10) {
      Picker(L.inspectorTitle, selection: $ui.detailsPage) {
        ForEach(SharedData.inspectorPages, id: \.self) { Text(Self.title($0)).tag($0) }
      }
      .labelsHidden()
      Slider(value: $position, in: 0...1)
        .disabled(ui.detailsPage != "chassis")
        .accessibilityLabel(Text(L.physicsHistory))
      ScrollView([.vertical, .horizontal]) {
        Text(text).font(.system(.body, design: .monospaced)).textSelection(.enabled)
          .frame(maxWidth: .infinity, alignment: .topLeading)
      }
      .defaultScrollAnchor(.topLeading)
    }
    .padding(16)
    .frame(minWidth: 440, minHeight: 420)
    .task(id: "\(ui.detailsPage) \(position)") {
      while !Task.isCancelled {
        let next = report()
        if next != text { text = next }
        try? await Task.sleep(for: .milliseconds(250))
      }
    }
  }

  private func report() -> String {
    let run = ui.run
    let history = run.physics
    let bench = run.isBench ? run.bench : nil
    let page: DetailsPage
    switch ui.detailsPage {
    case "chassis":
      var tick = UInt64.max
      if position < 1, let first = history.oldest?.ticks, let last = history.latest?.ticks {
        tick = first + UInt64(Double(last - min(first, last)) * position)
      }
      page = .chassis(
        count: history.count, lost: history.dropped, events: history.eventsLost,
        sample: history.sample(at: tick) ?? PhysicsV1())
    case "motors":
      page = .motors(run.newestRow, bench: bench)
    case "imu":
      page = .imu(run.newestRow, bench: bench, sample: history.latest, truth: run.newestTruth)
    case "sensors":
      let running = run.running || run.newestRow != nil || bench != nil
      page = .sensors(
        running ? run.newestRow : nil, bench: running ? bench : nil,
        callouts: (try? run.geometry.get())?.callouts ?? [])
    case "processors":
      if run.isBench { return run.mcuRegisterText(.dump) }
      page = .counters(run.counted)
    default:
      guard run.recordsPower, let recording = run.telemetryURL else { return L.inspectorNewRecording }
      power.follow(recording)
      if power.broken { return L.errorOutput(detail: recording.path) }
      page = .power(power.latest)
    }
    return FinishedRows.bundled?.page(page, lidar: run.hasLidar) ?? ""
  }
}
