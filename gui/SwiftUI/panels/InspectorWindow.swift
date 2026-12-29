// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The electrical channels of the run's recording, followed piece by piece
/// off the main thread.
@MainActor final class PowerFollower {
  private var file: URL?
  private var view: NativeView?
  private var offset: UInt64 = 0
  private var reading = false
  private(set) var latest = Electrical()

  func follow(_ recording: URL) {
    if recording != file {
      file = recording
      view = ViewRuntime.bundled.flatMap { NativeView(library: $0, packaged: $0) }
      (offset, reading, latest) = (0, false, Electrical())
    }
    // Bit 3: the recording has ended and all of it is in.
    guard !reading, latest.available & 8 == 0 else { return }
    reading = true
    let from = offset
    Task {
      let piece = await Task.detached(priority: .utility) { () -> Data in
        guard let handle = try? FileHandle(forReadingFrom: recording) else { return Data() }
        defer { try? handle.close() }
        try? handle.seek(toOffset: from)
        return (try? handle.read(upToCount: 524_288)) ?? Data()
      }.value
      guard recording == file else { return }
      reading = false
      if !piece.isEmpty, view?.feed(telemetry: piece) == true {
        offset += UInt64(piece.count)
        latest = view?.electrical() ?? latest
      }
    }
  }
}

/// The window of the run's details, a page at a time, as Linux and Windows
/// have it.
struct InspectorWindow: View {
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
      Picker(L.inspectorTitle, selection: $ui.inspectorPage) {
        ForEach(SharedData.inspectorPages, id: \.self) { Text(Self.title($0)).tag($0) }
      }
      .labelsHidden()
      Slider(value: $position, in: 0...1)
        .disabled(ui.inspectorPage != "chassis")
        .accessibilityLabel(Text(L.physicsHistory))
      ScrollView([.vertical, .horizontal]) {
        Text(text).font(.system(.body, design: .monospaced)).textSelection(.enabled)
          .frame(maxWidth: .infinity, alignment: .topLeading)
      }
      .defaultScrollAnchor(.topLeading)
    }
    .padding(16)
    .frame(minWidth: 440, minHeight: 420)
    .task(id: "\(ui.inspectorPage) \(position)") {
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
    switch ui.inspectorPage {
    case "chassis":
      var tick = UInt64.max
      if position < 1, let first = history.oldest?.ticks, let last = history.latest?.ticks {
        tick = first + UInt64(Double(last - min(first, last)) * position)
      }
      return InspectorPages.chassis(
        count: history.count, lost: history.dropped, events: history.eventsLost,
        sample: history.sample(at: tick) ?? PhysicsV1(), lidar: run.hasLidar)
    case "motors":
      return InspectorPages.motion(run.inspectorRow, lidar: run.hasLidar)
    case "imu":
      let row = run.inspectorRow
      return InspectorPages.imu(
        row, signals: row.flatMap { TraceLibrary.bundled?.signals($0) },
        sample: history.latest, truth: run.inspectorTruth, lidar: run.hasLidar)
    case "sensors":
      let readings = RobotReadings(
        running: run.running || run.inspectorRow != nil, sample: run.inspectorRow, scanner: run.scanner,
        bench: run.isBench ? run.bench : nil, imuBus: run.motorController ? "SPI2" : nil, lidar: run.hasLidar)
      let callouts = (try? run.geometry.get())?.callouts() ?? []
      return InspectorPages.sensors(callouts) { readings.reading($0).text }
    case "processors":
      return run.isBench ? InspectorPages.registers(run.bench) : InspectorPages.counters(run.counted)
    default:
      guard run.recordsPower, let recording = run.telemetryURL else { return L.inspectorNewRecording }
      power.follow(recording)
      return InspectorPages.power(power.latest)
    }
  }
}
