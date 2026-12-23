// SPDX-License-Identifier: Apache-2.0
import AppKit
import Combine
import Foundation
import SwiftUI
import UniformTypeIdentifiers

enum Pane: String, CaseIterable {
  case scope = "Logic analyzer"
  case bytes = "Bytes"
  case physics = "Physics"
  case console = "Console"
}
enum StopPoint: String {
  case version = "version"
  case imu = "IMU read"
}

@MainActor final class Session: ObservableObject {
  enum Phase { case loading, paused, running, pausing, stopped }
  @Published private(set) var phase: Phase = .loading {
    didSet { awake.hold(phase == .running) }
  }
  private let awake = Awake()
  @Published private(set) var snapshot: Snapshot?
  @Published private(set) var issue: String?
  @Published private(set) var waiting = false
  @Published private(set) var stopPoint: StopPoint?
  @Published var pane: Pane = .scope
  @Published var filter: Channel?
  @Published var span: UInt64 = 20 * ticksPerMS
  @Published var inspect: UInt64?
  @Published var rate = 1.0
  @Published var stepSize: UInt64 = 1
  @Published var measured = 0.0
  @Published var showFileError: String?
  @Published var motionView = false
  @Published var lidarView = false
  @Published private(set) var plan: FloorPlan?
  /// The engine's `lidar` command for `plan`'s scene file, geometry included.
  private var sceneCommand: String?
  /// The scene in use is the app's choice (File ▸ Open Scene…, the Scene menu).
  let scenes: SceneLibrary
  private var sceneWatch: AnyCancellable?
  @Published var speedMM = 0.0
  @Published var turnRate = 0.0
  @Published var sidebar = true
  @Published var details = true
  /// Shared Linux emulator run — displayed inline in paired console pane.
  let linux = LinuxRun()
  /// Whether the paired Linux+MCU consoles pane is shown at the bottom of the bench.
  @Published var linuxConsole = false
  private(set) var firmware: URL
  private var image: Data?
  private(set) var ram = 64
  private(set) var recording = Recording()
  let physics = PhysicsHistory()
  private(set) var physicsReader: PhysicsReader?
  private(set) var changed = Set<Int>()
  private(set) var peripheralChanges = Set<Int>()
  private var epoch = 0
  private var loop: Task<Void, Never>?
  private var engine: Engine
  /// The app's native runtime library; each engine is a thread running in it.
  private let runtime: URL
  var ticks: UInt64 { snapshot?.ticks ?? 0 }
  var running: Bool { phase == .running }
  var canStep: Bool { phase == .paused && !waiting && snapshot != nil }
  var canToggle: Bool { running || canStep }
  var status: String {
    switch phase {
    case .loading: return "Loading"
    case .paused: return ticks == 0 ? "At reset" : "Pause"
    case .running:
      if let stopPoint { return "Until " + stopPoint.rawValue }
      return "Running"
    case .pausing: return "Stopping"
    case .stopped: return "Stopped"
    }
  }
  /// `scenes` defaults to the app's list (`SceneLibrary.shared`).
  init(runtime: URL, firmware: URL, scenes: SceneLibrary? = nil) {
    self.firmware = firmware
    self.runtime = runtime
    let scenes = scenes ?? .shared
    self.scenes = scenes
    engine = Engine(runtime)
    physics.attach(library: runtime)
    sceneWatch = scenes.$current.dropFirst().removeDuplicates().sink { [weak self] _ in
      // Published before it is set: act once the new scene is in place.
      Task { @MainActor in self?.sceneChanged() }
    }
  }

  private struct SceneError: LocalizedError {
    let errorDescription: String?
  }

  /// The scene in use and the engine's command for it, read once per scene.
  @discardableResult
  private func loadScene() throws -> FloorPlan {
    guard let url = scenes.current else {
      throw SceneError(errorDescription: "No scene is configured. Choose one with File ▸ Open Scene….")
    }
    if let plan, plan.source == url, sceneCommand != nil { return plan }
    let loaded = try FloorPlan.read(from: url, runtime: runtime)
    sceneCommand = try NativeRuntime.sceneCommand(library: runtime, scene: url)
    plan = loaded
    return loaded
  }

  /// The scene's command with the robot at `position`, or at the scene's
  /// start.
  private func placed(_ plan: FloorPlan, at position: [Double]?) -> String? {
    sceneCommand.map { NativeRuntime.placing($0, at: position ?? plan.start) }
  }

  /// Another scene was chosen: what showed the old one shows the new one, and
  /// a bench with the house attached starts again from cold in the new one.
  private func sceneChanged() {
    let shown = plan != nil
    plan = nil
    sceneCommand = nil
    let attached = lidarView || snapshot?.lidar != nil
    guard shown || attached else { return }
    do { try loadScene() } catch {
      showFileError = "The scene is unavailable. " + error.localizedDescription
      return
    }
    if attached { reset() }
  }

  func reset(file: URL? = nil, profile: Int? = nil, approach: [Double]? = nil) {
    loop?.cancel()
    epoch += 1
    let token = epoch
    let prior = engine
    if let file {
      firmware = file
      image = nil
    }
    if let profile { ram = profile }
    engine = Engine(runtime)
    let active = engine
    let path = firmware
    let memory = ram
    phase = .loading
    speedMM = 0
    turnRate = 0
    if !motionView && (filter == .left || filter == .right) { filter = nil }
    stopPoint = nil
    measured = 0
    inspect = nil
    waiting = false
    issue = nil
    snapshot = nil
    recording = Recording(api: TraceLibrary.load(runtime))
    physicsReader = nil
    physics.clear()
    changed = []
    peripheralChanges = []
    loop = Task {
      await prior.close()
      guard token == epoch else { return }
      do {
        guard recording.api != nil else { throw CocoaError(.executableLink) }
        let data: Data
        if let image {
          data = image
        } else {
          data = try await Task.detached(priority: .userInitiated) { try Data(contentsOf: path) }
            .value
          guard token == epoch else { return }
          image = data
        }
        var s = try await active.start(image: data, ram: memory)
        if token == epoch && lidarView && s.error == nil, let plan, let command = placed(plan, at: approach) {
          s = try await active.request(command)
        } else if token == epoch && motionView && s.error == nil {
          s = try await active.request("drive 0 0")
        }
        guard token == epoch else {
          await active.close()
          return
        }
        let reader = await active.physicsReader
        guard token == epoch else { return }
        physicsReader = reader
        phase = .paused
        receive(s)
        if approach != nil && canStep { drive(0.18, 0) }
      } catch { if token == epoch { fail(error.localizedDescription) } }
    }
  }

  private func receive(_ state: Snapshot) {
    changed = []
    peripheralChanges = []
    if let prior = snapshot {
      for i in state.peripherals.indices where state.peripherals[i] != prior.peripherals[i] {
        peripheralChanges.insert(i)
      }
      for i in state.regs.indices where state.regs[i] != prior.regs[i] { changed.insert(i) }
    }
    if state.motion != nil { physics.drain(physicsReader) }
    recording.append(state.events)
    if let m = state.motion { recording.appendMotion(m) }
    if let signals = state.sensors { recording.sensorEvents.append(contentsOf: signals.changes) }
    if let sample = recording.scan.drive(state) { recording.driveSamples.append(sample) }
    if let scan = state.lidar { recording.scan.append(scan) }
    snapshot = state.error != nil && state.ticks == 0 && state.hclk == 0 ? nil : state
    if let error = state.error { fail(error) }
  }
  private func fail(_ message: String) {
    phase = .stopped
    issue = message
    stopPoint = nil
    waiting = false
    let failedEngine = engine
    Task { await failedEngine.close() }
  }

  var canDrive: Bool { !waiting && (running || canStep) }
  func drive(_ speed: Double, _ turn: Double, start: Bool = true) {
    guard canDrive else { return }
    speedMM = speed * 1000
    turnRate = turn
    let token = epoch
    let active = engine
    let wasPaused = canStep
    waiting = true
    Task {
      do {
        let reply = try await active.request("drive \(speed) \(turn)")
        guard token == epoch else { return }
        waiting = false
        // Changing the command does not advance virtual time or drain a
        // step. Never replace a newer snapshot with an older command receipt.
        if reply.ticks >= ticks { receive(reply) }
        if wasPaused && canStep && start { run() }
      } catch { if token == epoch { fail(error.localizedDescription) } }
    }
  }
  func openMotion() {
    lidarView = false
    motionView = true
    if snapshot?.motion == nil && canDrive { drive(0, 0, start: false) }
  }

  /// Load the scene if not already loaded (used by explore pane without opening LiDAR session).
  func ensurePlan() {
    do { try loadScene() } catch {
      showFileError = "The scene is unavailable. " + error.localizedDescription
    }
  }

  func openLidar(at position: [Double]? = nil) {
    guard canDrive else { return }
    let plan: FloorPlan
    do { plan = try loadScene() } catch {
      showFileError = "The scene is unavailable. " + error.localizedDescription
      return
    }
    motionView = true
    lidarView = true
    if snapshot?.lidar != nil && position == nil { return }
    guard let command = placed(plan, at: position) else { return }
    let active = engine
    let token = epoch
    waiting = true
    Task {
      do {
        let reply = try await active.request(command)
        guard token == epoch else { return }
        waiting = false
        if position != nil, let refusal = reply.error {
          // The engine refused the start (in a scene with a mesh it checks
          // the body's room there). The scene stays where it was and the
          // bench goes on; the reason is shown in the scene.
          issue = refusal
          return
        }
        if position != nil { issue = nil }
        if reply.ticks >= ticks { receive(reply) }
      } catch { if token == epoch { fail(error.localizedDescription) } }
    }
  }

  func saveScan() {
    let csv: String
    do { csv = try recording.scan.csv() } catch { showFileError = error.localizedDescription; return }
    let panel = NSSavePanel()
    panel.directoryURL = Bundle.main.bundleURL.deletingLastPathComponent()
    panel.nameFieldStringValue = "S50-LiDAR-\(ticks).csv"
    panel.allowedContentTypes = [.commaSeparatedText]
    if panel.runModal() == .OK, let url = panel.url {
      do { try csv.write(to: url, atomically: true, encoding: .utf8) } catch {
        showFileError = error.localizedDescription
      }
    }
  }

  func toggle() {
    if running { pause() } else if canStep { run() }
  }
  func pause() {
    guard running else { return }
    stopPoint = nil
    phase = .pausing
    // A quantum already in flight must be received before acknowledging pause.
    loop?.cancel()
  }
  func run(until goal: StopPoint? = nil) {
    guard canStep else { return }
    inspect = nil
    stopPoint = goal
    measured = 0
    phase = .running
    let token = epoch
    let active = engine
    let targetBytes = snapshot?.dataBytes ?? 0
    let repliesBefore = snapshot?.replies ?? 0
    loop = Task {
      var start = ProcessInfo.processInfo.systemUptime
      var startTick = ticks
      do {
        try await active.play(
          rate: rate, requestVersion: goal == .version && snapshot?.version == true
        ) { [self] state in
          guard token == epoch else { return nil }
          receive(state)
          guard running else { return nil }
          if (goal == .imu && state.dataBytes > targetBytes)
            || (goal == .version && state.version && state.replies > repliesBefore)
          {
            return nil
          }
          let now = ProcessInfo.processInfo.systemUptime
          if now - start >= 0.35 {
            measured = Double(state.ticks - startTick) / 72e6 / (now - start)
            start = now
            startTick = state.ticks
          }
          return rate
        }
      } catch { if token == epoch { fail(error.localizedDescription) } }
      if token == epoch && phase != .stopped {
        phase = .paused
        stopPoint = nil
      }
    }
  }
  func step(_ count: UInt64? = nil) {
    guard canStep else { return }
    inspect = nil
    waiting = true
    let token = epoch
    let active = engine
    let n = count ?? stepSize
    loop = Task {
      do {
        let s = try await active.request("step \(n)")
        guard token == epoch else { return }
        receive(s)
        waiting = false
      } catch { if token == epoch { fail(error.localizedDescription) } }
    }
  }
  func selectFirmware() {
    let panel = NSOpenPanel()
    panel.prompt = "Load"
    panel.title = "STM32 firmware · raw image"
    panel.directoryURL = firmware.deletingLastPathComponent()
    panel.canChooseDirectories = false
    panel.allowsMultipleSelection = false
    if let bin = UTType(filenameExtension: "bin") { panel.allowedContentTypes = [bin] }
    if panel.runModal() == .OK, let url = panel.url { reset(file: url) }
  }
  func save(reportsOnly: Bool = false) {
    let panel = NSSavePanel()
    let api = recording.api
    let events = reportsOnly ? [] : recording.all
    let reports = reportsOnly ? recording.reports : []
    panel.directoryURL = Bundle.main.bundleURL.deletingLastPathComponent()
    panel.nameFieldStringValue = "S50-\(reportsOnly ? "TLV7-" : "")\(ticks).csv"
    panel.allowedContentTypes = [.commaSeparatedText]
    if panel.runModal() == .OK, let url = panel.url {
      Task {
        do {
          try await Task.detached(priority: .utility) {
            guard let api else { throw CocoaError(.executableLink) }
            let csv = try reportsOnly ? api.motionCSV(reports) : api.transfersCSV(events)
            try csv.write(to: url, atomically: true, encoding: .utf8)
          }.value
        } catch { showFileError = error.localizedDescription }
      }
    }
  }
  /// End the bench's own MCU; a robot run goes on.
  func closeBench() {
    loop?.cancel()
    epoch += 1
    let child = engine
    Task { await child.close() }
    phase = .stopped
  }
  func shutdown() {
    closeBench()
    // Stop the shared Linux emulator on app termination only — not on MCU reset/reload.
    linux.stop()
  }
}
