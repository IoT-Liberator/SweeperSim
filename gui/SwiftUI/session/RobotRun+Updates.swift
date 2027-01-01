// SPDX-License-Identifier: Apache-2.0
import Foundation

/// What the run says of itself in words, as `sweepersim_app_read_v1` gives it.
private struct Said: Decodable {
  struct Parts: Decodable {
    struct Fitted: Decodable {
      let id: String
      let fitted: Bool
    }
    let mcu_console: Bool
    let removable: [Fitted]
  }
  let phase, fault: String
  let engine: String?
  let log_file, recording, scene: String?
  let commands: [PhoneCommand]
  let parts: Parts?
}

private struct ConsoleAsk: Encodable {
  let linux: Bool
  let after: Int
}

/// Takes in what the session has: the state of each poll, and the rows and
/// words whose revisions it moved.
extension RobotRun {
  /// What changes often is taken at most this often, in seconds, but for what
  /// an action leaves.
  private static let interval = 0.05

  /// `now`: take everything that has changed, whenever it was last taken.
  func poll(now: Bool = false) {
    let state = handle.poll()
    last = state
    apply(state, now: now)
    schedule()
  }

  /// Polls while something goes on, and while a page of an ended run follows
  /// its recording; also under menus, a live resize and a quit that waits.
  private func schedule() {
    let busy = last.flags & SWEEPERSIM_APP_BUSY != 0 || launching || whenClosed != nil
    let interval: Double? = busy ? 1.0 / 60 : shownRun != 0 && (wantsCloud || wantsPower) ? 0.25 : nil
    guard interval != poller.map(\.timeInterval) else { return }
    poller?.invalidate()
    poller = interval.map { interval in
      let timer = Timer(timeInterval: interval, repeats: true) { [weak self] timer in
        nonisolated(unsafe) let timer = timer
        MainActor.assumeIsolated {
          if let self { self.poll() } else { timer.invalidate() }
        }
      }
      RunLoop.main.add(timer, forMode: .common)
      return timer
    }
  }

  private func apply(_ state: sweepersim_app_state, now: Bool) {
    let flags = state.flags
    if let closed = whenClosed, flags & SWEEPERSIM_APP_CLOSED != 0 {
      whenClosed = nil
      closed()
    }
    let starting = flags & SWEEPERSIM_APP_STARTING != 0
    if resetting && (starting || state.run != shownRun), let last = lastStart {
      resetting = false
      loading(bench: last.bench, records: last.records)
    }
    // While a session starts, the run and its rows are still the old ones.
    if starting { return }
    if launching {
      if state.run != 0 && state.run != shownRun && state.run != staleRun {
        if shownRun != 0 { startOver() }
      } else if flags & SWEEPERSIM_APP_BUSY == 0 {
        // No session came: the run before, if any, stays as it is.
        let said = handle.read(Said.self, "said")
        let why = said?.fault ?? ""
        fail(why)
        linuxConsole.note(why)
        if let said { (phase, toldFault) = (said.phase, said.fault) }
        // The window may show the scene that did not open.
        if shownRun != 0 { showScene(said) }
        return
      } else {
        return
      }
    }
    guard state.run != 0, state.run != staleRun else { return }
    if state.run != shownRun { show(state) }

    let goes = flags & SWEEPERSIM_APP_RUNNING != 0
    let halts = goes && flags & SWEEPERSIM_APP_PAUSED != 0
    let steps = flags & SWEEPERSIM_APP_STEPPING != 0
    if running != goes { running = goes }
    if paused != halts {
      paused = halts
      effectiveSpeed = nil
    }
    let ending = flags & SWEEPERSIM_APP_STOPPING != 0
    if stopping != ending { stopping = ending }
    if !isBenchRun {
      if stepping != steps { stepping = steps }
    } else {
      let busy = goes && (steps || !halts)
      if benchBusy != busy { benchBusy = busy }
      if flags & SWEEPERSIM_APP_AWAITING == 0 && benchUntil != nil { benchUntil = nil }
    }
    awake.hold(goes && !halts)

    let time = ProcessInfo.processInfo.systemUptime
    guard now || flags != taken.flags || time - takenAt >= Self.interval else { return }
    takenAt = time
    if state.said_revision != taken.said_revision { takeSaid() }
    takeRows(state)
    taken = state
    if !goes { ended() }
  }

  /// A run that was not shown before.
  private func show(_ state: sweepersim_app_state) {
    shownRun = state.run
    launching = false
    // Nothing of it has been taken.
    taken = sweepersim_app_state()
    taken.said_revision = .max
    toldFault = ""
    // Where the first start could not open the scene chosen, another one runs.
    showScene(handle.read(Said.self, "said"))
    cloudList = state.cloud_list
    cloudRead = 0
    isBenchRun = state.flags & SWEEPERSIM_APP_BENCH != 0
    controls = RunControls(
      pace: state.flags & SWEEPERSIM_APP_TAKES_SPEED != 0, step: state.flags & SWEEPERSIM_APP_TAKES_STEP != 0)
    if let library = RobotCatalog.library {
      physics.show(PhysicsView(library: library) { [weak self] in self?.handle.view })
    }
    truePlace = watch
    softReader = softSkin
    if !isBenchRun {
      brushes.attach(physics.shared)
      robotLive.attach { [weak self] in self?.newestRow }
    }
  }

  private func showScene(_ said: Said?) {
    guard let scene = said?.scene else { return }
    showsScene?(URL(fileURLWithPath: scene, isDirectory: false).standardizedFileURL)
  }

  private func takeSaid() {
    guard let said = handle.read(Said.self, "said") else { return }
    if phase != said.phase { phase = said.phase }
    if engine != said.engine { engine = said.engine }
    if said.fault != toldFault {
      toldFault = said.fault
      if !said.fault.isEmpty {
        failure = said.fault
        linuxConsole.note(said.fault)
      }
    }
    let log = said.log_file.map { URL(fileURLWithPath: $0) }
    let recording = said.recording.map { URL(fileURLWithPath: $0) }
    if rawOutputURL != log { rawOutputURL = log }
    if telemetryURL != recording { telemetryURL = recording }
    if commands.map(\.id) != said.commands.map(\.id) { commands = said.commands }
    guard let parts = said.parts else { return }
    if runHasMcuConsole != parts.mcu_console { runHasMcuConsole = parts.mcu_console }
    // A part that was once moved stays in the list, for the drawing to move back.
    var changed = changedParts
    for part in parts.removable {
      let listed = removableParts.first { $0.id == part.id }
      if changed[part.id] != nil || listed?.fitted != part.fitted { changed[part.id] = part.fitted }
    }
    if changed != changedParts { changedParts = changed }
  }

  private func takeRows(_ state: sweepersim_app_state) {
    let bench = isBenchRun
    func set<T: Equatable>(_ path: ReferenceWritableKeyPath<RobotRun, T>, _ value: T) {
      if self[keyPath: path] != value { self[keyPath: path] = value }
    }
    set(\.effectiveSpeed, paused || state.speed_reached < 0 ? nil : state.speed_reached)
    let gap = state.flags & SWEEPERSIM_APP_GAP != 0
    set(\.syncGapMs, gap ? state.gap_ms : nil)
    set(\.syncLagging, gap ? state.flags & SWEEPERSIM_APP_LAGGING != 0 : nil)
    if state.lamp_pct >= 0 { set(\.liveLedPwmPct, state.lamp_pct) }

    if state.live_revision != taken.live_revision, let row = newestRow {
      if row.flags & UInt32(SWEEPERSIM_LIVE_SCANNER) != 0 {
        set(\.scanner, row.rpm > 0 ? .turning(rpm: row.rpm) : .stopped)
      }
      if bench { takeBench(handle) }
    }
    if state.registers_revision != taken.registers_revision, self.bench != nil {
      let rows = handle.rows(SWEEPERSIM_APP_REGISTERS, as: sweepersim_value_v1.self)
      self.bench?.registers = Dictionary(rows.map { (rowText($0.name), $0.value) }) { _, last in last }
    }
    if state.tick > 0 || self.bench != nil { set(\.virtualSeconds, Double(state.tick) / 72e6) }
    if state.flags & SWEEPERSIM_APP_POSE != 0 && (!bench || self.bench?.moves == true) {
      let pose = (x: state.pose.0, y: state.pose.1, yaw: state.pose.2)
      if livePose.map({ $0 != pose }) ?? true { livePose = pose }
    }
    if state.trail_revision != taken.trail_revision {
      let rows = handle.rows(SWEEPERSIM_APP_TRAIL, as: sweepersim_point_v1.self)
      set(\.poseTrail, rows.map { CGPoint(x: $0.x, y: $0.y) })
    }
    if state.scan_revision != taken.scan_revision {
      set(\.scanBeams, handle.rows(SWEEPERSIM_APP_SCAN, as: sweepersim_ray_v1.self).map(Beam.init))
    }
    if state.map_revision != taken.map_revision { takeMap(handle) }
    if state.consoles_revision != taken.consoles_revision {
      takeConsole(handle, \.linuxConsole, linux: true)
      takeConsole(handle, \.mcuConsole, linux: false)
    }
    if state.counters_revision != taken.counters_revision {
      let rows = handle.rows(SWEEPERSIM_APP_COUNTERS, as: sweepersim_value_v1.self)
      counters = Dictionary(rows.map { (rowText($0.name), $0.value) }) { _, last in last }
    }
    if state.gaps_revision != taken.gaps_revision {
      let rows = handle.rows(SWEEPERSIM_APP_GAPS, as: sweepersim_app_gap.self)
      set(\.traceGaps, TraceGaps(gaps: rows.map { .init(from: $0.from, to: $0.to == .max ? nil : $0.to) }))
    }
    set(\.mcuTransfers, Int(rowArray(state.transfers, of: UInt64.self).reduce(0, +)))
    if state.physics_revision != taken.physics_revision || state.samples_lost != taken.samples_lost
      || state.events_lost != taken.events_lost
    {
      physics.update(lost: state.samples_lost, eventsLost: state.events_lost)
      if !bench { brushes.collect(physics) }
    }
    if state.soft_revision != taken.soft_revision {
      softSkin.tell(handle.rows(SWEEPERSIM_APP_SOFT, as: sweepersim_triangle_v1.self))
    }
    takeCloud(handle, state)
  }

  /// The MCU alone as it stands now.
  private func takeBench(_ handle: AppHandle) {
    guard let row = handle.rows(SWEEPERSIM_APP_MCU, as: sweepersim_mcu_v1.self).first else { return }
    let first = bench == nil
    var state = bench ?? BenchState(row: row)
    state.row = row
    bench = state
    // A refused start leaves the bench without a scene, and says why.
    if first && state.why != nil && !state.halted { benchHouse = false }
  }

  private func takeMap(_ handle: AppHandle) {
    var map = robotMap
    if let head = handle.rows(SWEEPERSIM_APP_MAP, as: sweepersim_map_v1.self).first {
      map.take(
        head: head, classes: handle.rows(SWEEPERSIM_APP_MAP_CLASSES),
        rooms: handle.rows(SWEEPERSIM_APP_MAP_ROOMS), labels: handle.rows(SWEEPERSIM_APP_ROOMS))
    }
    map.take(path: handle.rows(SWEEPERSIM_APP_PATH))
    if map != robotMap { robotMap = map }
  }

  private func takeConsole(_ handle: AppHandle, _ path: ReferenceWritableKeyPath<RobotRun, ShownConsole>, linux: Bool) {
    let after = self[keyPath: path].ended
    guard let news = AppWords.read(ConsoleNews.self, "console", ConsoleAsk(linux: linux, after: after), of: handle),
      self[keyPath: path].differs(from: news)
    else { return }
    self[keyPath: path].take(news)
  }

  /// The points beyond those read, while the cloud is shown.
  private func takeCloud(_ handle: AppHandle, _ state: sweepersim_app_state) {
    if state.cloud_list != cloudList {
      cloudList = state.cloud_list
      cloudRead = 0
      clearCloud()
    }
    guard wantsCloud else { return }
    while cloudRead < Int(state.cloud_points) {
      let rows = handle.rows(SWEEPERSIM_APP_CLOUD, from: cloudRead, as: sweepersim_cloud_point_v1.self)
      guard !rows.isEmpty else { break }
      cloudRead += rows.count
      cloud.append(rows)
    }
  }
}
