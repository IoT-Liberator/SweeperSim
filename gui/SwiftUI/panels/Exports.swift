// SPDX-License-Identifier: Apache-2.0
import AppKit
import SwiftUI

/// The CSV files a run offers, written where the user chooses. The text of the
/// transfers is built off the main thread: a long run has millions.
@MainActor struct ExportButtons: View {
  let run: RobotRun

  var body: some View {
    Button(L.latestExportTransfers) {
      save(\.transfers, ["transfers": ["mcu": true, "linux": true, "tick": UInt64.max] as [String: Any]])
    }
    .disabled(run.mcuTransfers == 0)
    Button(L.latestExportScan) { save(\.scan, "scan") }
      .disabled(run.scanBeamCount == 0)
  }

  private func save(_ file: KeyPath<ShellWords, ShellWords.NewFile>, _ what: Any) {
    let panel = NSSavePanel()
    FinishedRows.bundled?.shell()?[keyPath: file].offer(in: panel)
    guard panel.runModal() == .OK, let url = panel.url else { return }
    let run = run
    guard let job = run.handle?.job(what) else { return }
    Task {
      let failed = await Task.detached(priority: .userInitiated) { () -> String? in
        guard let text = job.finish() else { return L.errorCsv(detail: url.path) }
        return await writeCSV(text, to: url)
      }.value
      if let failed { run.failure = failed }
    }
  }
}
