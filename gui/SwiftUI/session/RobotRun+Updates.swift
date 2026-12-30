// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Takes in what the run's reader hands over.
extension RobotRun {
  func take(cloudOf update: RunUpdate) {
    if update.cloudBegan { clearCloud() }
    for batch in update.cloud { cloud.append(batch) }
  }

  /// Show what the run's reader hands over.
  func apply(_ update: RunUpdate) {
    // A call that changes nothing would still rebuild the console's view.
    if update.linux.total > 0 { linuxConsole.append(update.linux.lines, of: update.linux.total) }
    if update.mcu.total > 0 || update.mcuWaiting != nil {
      mcuConsole.append(update.mcu.lines, of: update.mcu.total, waiting: update.mcuWaiting)
    }
    physics.append(update.physics, lost: update.samplesLost, eventsLost: update.eventsLost)
    physics.observe(update.places)
    brushes.collect(physics)
    if let span = update.transfersLost {
      traceGaps.stop(at: span.from)
      traceGaps.start(at: span.to)
    }
    if !update.transfers.isEmpty {
      recording.append(rows: update.transfers)
      mcuTransfers = recording.total
    }
    if let beams = update.beams {
      scanBeams = beams
      if isBenchRun { recording.scan.setBeams(beams, preview: update.previewScan) }
    }
    take(cloudOf: update)
    if let led = update.led, liveLedPwmPct != led { liveLedPwmPct = led }
    if let scanner = update.scanner, scanner != self.scanner { self.scanner = scanner }
    if let map = update.map, map != robotMap { robotMap = map }
    if let progress = update.progress {
      let flags = progress.flags
      virtualSeconds = Double(progress.ns) / 1e9
      let gap = flags & SWEEPERSIM_PROGRESS_GAP != 0
      syncGapMs = gap ? progress.gap_ms : nil
      syncLagging = gap ? flags & SWEEPERSIM_PROGRESS_LAGGING != 0 : nil
      effectiveSpeed = paused || flags & SWEEPERSIM_PROGRESS_SPEED == 0 ? nil : progress.speed
    }
    if let trail = update.trail { poseTrail = trail }
    if let row = update.pose, !isBenchRun {
      let pose = (x: row.x, y: row.y, yaw: row.yaw)
      if livePose.map({ $0 != pose }) ?? true { livePose = pose }
    }
    if let state = update.bench, isBenchRun { receive(bench: state) }
    if let told = update.counters { counters = told }
    if update.paused && isBenchRun { benchPaused() }
    if let problem = update.failure { linuxConsole.append([L.errorOutput(detail: problem)]) }
    if let ended = update.ended { finish(ended, readFailed: update.failure != nil) }
  }
}
