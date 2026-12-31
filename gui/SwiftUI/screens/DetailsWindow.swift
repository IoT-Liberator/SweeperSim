// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The window of the run's details, a page at a time, as Linux and Windows
/// have it.
struct DetailsWindow: View {
  static let id = "inspector"
  @ObservedObject var ui: RobotUI
  /// Where the joints' history stands; the end follows the run.
  @State private var position = 1.0
  /// The tick the slider was put on, which stays while the history grows.
  @State private var tick = UInt64.max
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
    .onChange(of: position) {
      let history = ui.run.physics
      tick = .max
      if position < 1, let first = history.oldest?.ticks, let last = history.latest?.ticks {
        tick = first + UInt64(Double(last - min(first, last)) * position)
      }
    }
    .onChange(of: ui.run.robotReadings) { position = 1 }
    .task(id: "\(ui.detailsPage) \(tick)") {
      while !Task.isCancelled {
        let next = report()
        if next != text { text = next }
        try? await Task.sleep(for: .milliseconds(250))
      }
    }
    .onChange(of: ui.detailsPage, initial: true) { ui.run.wantsPower = ui.detailsPage == "power" }
    .onDisappear { ui.run.wantsPower = false }
  }

  private func report() -> String {
    let run = ui.run
    var ask = PageAsk(name: ui.detailsPage, run: run.shownRun, lidar: run.hasLidar)
    switch ui.detailsPage {
    case "chassis":
      ask.tick = tick
    case "motors", "imu": break
    case "sensors":
      ask.sensors = ((try? run.geometry.get())?.callouts ?? []).map { [$0.name, $0.part] }
    case "processors":
      if run.isBench { return run.mcuRegisterText(.dump) }
      ask.counters = run.counted
    default:
      guard run.recordsPower else { return L.inspectorNewRecording }
    }
    return AppWords.read(String.self, "page", ask, of: run.handle) ?? L.sensorValueNoSignal
  }
}

/// The page the window shows, with what the window alone knows for it.
private struct PageAsk: Encodable {
  let name: String
  let run: UInt64
  let lidar: Bool
  var tick: UInt64?
  var sensors = [[String]]()
  var counters = [String: String]()
}
