// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI
import UniformTypeIdentifiers

/// The CSV files a run offers, written where the user chooses. The text of the
/// transfers is built off the main thread: a long run has millions.
@MainActor struct ExportButtons: View {
  let run: RobotRun

  var body: some View {
    Button(L.latestExportTransfers) {
      let recording = run.mcuRecording
      let api = recording.api, rows = recording.all, gaps = run.traceGaps
      save("transfers-\(rows.last?.tick ?? 0)") {
        guard let api else { throw CocoaError(.executableLink) }
        return try api.transfersCSV(rows, gaps: gaps)
      }
    }
    .disabled(run.mcuTransfers == 0)
    Button(L.latestExportScan) {
      // A copy of this sweep alone: 360 beams at most.
      let history = ScanHistory(api: run.mcuRecording.api)
      history.setBeams(run.scanBeams)
      let text = Result { try history.csv() }
      save("LiDAR-\(run.scanBeams.map(\.tick).max() ?? 0)") { try text.get() }
    }
    .disabled(run.scanBeamCount == 0)
  }

  private func save(_ name: String, _ text: @escaping @Sendable () throws -> String) {
    let panel = NSSavePanel()
    panel.nameFieldStringValue = name + ".csv"
    panel.allowedContentTypes = [.commaSeparatedText]
    guard panel.runModal() == .OK, let url = panel.url else { return }
    let run = run
    Task {
      let failed = await Task.detached(priority: .userInitiated) { () -> String? in
        do { return await writeCSV(try text(), to: url) } catch {
          return L.errorCsv(detail: error.localizedDescription)
        }
      }.value
      if let failed { run.failure = failed }
    }
  }
}
