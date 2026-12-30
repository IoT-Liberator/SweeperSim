// SPDX-License-Identifier: Apache-2.0
import QuartzCore
import SceneKit
import SwiftUI

/// The 3D Model screen: a robot's model, its camera and its brushes.
struct ModelScreen: View {
  let run: RobotRun
  let ui: RobotUI
  @ObservedObject var state: ModelViewState
  @ObservedObject private var history: PhysicsHistory
  @Environment(\.colorScheme) private var scheme
  @Environment(\.accessibilityReduceMotion) private var reduceMotion
  @State private var rig: MechanicsRig?
  /// The robot `rig` was read for, and whether reading it failed.
  @State private var loaded: String?
  @State private var failed = false

  init(run: RobotRun, ui: RobotUI, state: ModelViewState) {
    self.run = run
    self.ui = ui
    self.state = state
    history = run.physics
  }

  /// The session's robot; at rest, any other can be looked at, never animated
  /// with another robot's samples.
  private var shown: RobotChoice { run.running ? run.robot : state.preview ?? run.robot }

  private var choices: [RobotChoice] {
    RobotChoice.all + (run.robot.file == nil ? [] : [run.robot])
  }

  private var sample: PhysicsV1? {
    guard shown == run.robot, let frame = history.latest, frame.model == rig?.profile else { return nil }
    return frame
  }

  private var brushPreview: Bool { !run.running && sample == nil }

  private var status: String {
    guard sample != nil else { return run.running ? L.sensorValueNoSignal : L.modelNeutral }
    guard run.running else { return L.modelLast }
    return run.paused ? L.phasePaused : L.modelLive
  }

  var body: some View {
    ZStack {
      if let rig, loaded == shown.value {
        ModelScene(rig: rig, camera: $state.camera, dark: scheme == .dark,
          changedParts: shown == run.robot ? run.changedParts : [:],
          sample: sample, brushes: run.brushes,
          previewDrive: brushPreview && !state.camera.label ? state.spinning : .off, slow: state.slow,
          reader: run.running && !run.paused && sample != nil ? run.physics : nil,
          running: run.running && !run.paused)
          .id(ObjectIdentifier(rig))
          .accessibilityElement(children: .ignore)
          .accessibilityLabel(Text(L.modelView3d))
          .accessibilityValue(Text(status))
          .accessibilityHint(Text(L.viewHint))
      } else {
        if failed { ContentUnavailableView(L.errorModel, systemImage: "cube") }
      }
      VStack(spacing: 8) {
        HStack(spacing: 12) {
          HStack(spacing: 10) {
            if run.running {
              Text(shown.title).font(.headline)
            } else {
              Picker(L.modelPreview, selection: Binding(get: { shown }, set: { state.preview = $0 == run.robot ? nil : $0 })) {
                ForEach(choices, id: \.self) { robot in
                  Text(robot.title).tag(robot)
                }
              }
              .labelsHidden().fixedSize().accessibilityLabel(Text(L.modelPreview))
            }
            Text(status).font(.callout).foregroundStyle(.secondary)
          }
          .padding(8).glassEffect(.regular, in: Capsule())
          Spacer(minLength: 0)
          controls
        }
        Spacer(minLength: 0)
        // Beside the robot's column the bar may not have the room for one row.
        ViewThatFits(in: .horizontal) {
          HStack(spacing: 10) {
            cameraButtons
            brushControls
            Spacer()
            scannerSpeed
            Spacer()
            Text(L.viewHint)
          }
          .fixedSize(horizontal: false, vertical: true)
          VStack(alignment: .leading, spacing: 8) {
            HStack(spacing: 10) {
              cameraButtons
              Spacer()
              scannerSpeed
            }
            HStack(spacing: 10) { brushControls }
            Text(L.viewHint)
          }
        }
        .lineLimit(1)
        .font(.callout).foregroundStyle(.secondary)
      }
      .padding(12)
    }
    .background(Theme.panel)
    .onChange(of: reduceMotion) { if reduceMotion { state.spinning = .off } }
    .onChange(of: shown.value) {
      if state.camera.label { state.camera = .overhead(underside: true) }
    }
    .task(id: "\(shown.value) \(scheme) \(run.robotReadings)") { await load() }
  }

  @ViewBuilder private var cameraButtons: some View {
    Button(L.modelTop) { state.camera = .overhead(underside: false) }
    Button(L.modelUnderside) { state.camera = .overhead(underside: true) }
    if rig?.plate != nil && RatingPlate.artwork != nil {
      Button(L.modelLabel) {
        state.camera = OrbitCamera(yaw: 0, elevation: -.pi / 2, zoom: 6, label: true)
      }
    }
    OpenDetails(ui: ui, page: "chassis", title: L.menuInspect)
  }

  /// The preview's brush switches, or how fast the run's brushes turn and,
  /// while it goes on, how that is known.
  @ViewBuilder private var brushControls: some View {
    if brushPreview, let rig, !state.camera.label {
      brushControl(L.modelMainBrush, $state.spinning.main, rig.mainRPM)
      brushControl(rig.sideBrushes == 2 ? L.modelSideBrushes : L.modelSideBrush, $state.spinning.side, rig.sideRPM)
      Toggle(L.modelSlowMotion, isOn: $state.slow).toggleStyle(ChipToggleStyle(symbol: "tortoise"))
    } else if let rig, let sample {
      if rig.mainRPM > 0 { brushSpeed(L.modelMainBrush, sample.mainBrush ? rig.mainRPM : 0) }
      if rig.sideRPM > 0 {
        brushSpeed(rig.sideBrushes == 2 ? L.modelSideBrushes : L.modelSideBrush, sample.sideBrush ? rig.sideRPM : 0)
      }
      if run.running, !run.paused, sample.mainBrush || sample.sideBrush {
        Label(L.modelEstimatedMotion, systemImage: "arrow.triangle.2.circlepath")
      }
    }
  }

  @ViewBuilder private var scannerSpeed: some View {
    if let s = sample, s.hasHead {
      Label("\(L.sensorLidar) \(Units.rpm(s.rpm)) rpm", systemImage: s.spinning ? "arrow.clockwise" : "stop.circle")
        .monospacedDigit()
    }
  }

  private func brushSpeed(_ title: String, _ rpm: Double) -> some View {
    Text("\(title) \(Units.rpm(rpm)) rpm").monospacedDigit()
  }

  private func brushControl(_ title: String, _ active: Binding<Bool>, _ rpm: Double) -> some View {
    Toggle(isOn: active) {
      HStack(spacing: 5) {
        Text(title)
        Text(Units.rpm(rpm) + " rpm").monospacedDigit()
      }
    }
    .toggleStyle(ChipToggleStyle(symbol: "arrow.triangle.2.circlepath"))
  }

  /// The files are read off the thread that draws.
  private func load() async {
    let value = shown.value, url = shown.description
    failed = false
    guard let library = ViewRuntime.bundled else { failed = true; return }
    let mesh = try? await Task.detached { try RobotMesh.read(url, library: library) }.value
    guard !Task.isCancelled else { return }
    if let mesh { run.drew(value, meshFault: mesh.fault) }
    rig = mesh.flatMap { try? MechanicsRig(mesh: $0, dark: scheme == .dark, library: library, artwork: RatingPlate.artwork) }
    loaded = value
    failed = rig == nil
  }

  private var controls: some View {
    HStack(spacing: 2) {
      icon("rotate.left", L.viewRotateLeft) { state.camera.orbit(-.pi / 8, 0) }
      icon("rotate.right", L.viewRotateRight) { state.camera.orbit(.pi / 8, 0) }
      icon("chevron.up", L.viewTiltUp) { state.camera.orbit(0, .pi / 8) }
      icon("chevron.down", L.viewTiltDown) { state.camera.orbit(0, -.pi / 8) }
      Divider().frame(height: 16)
      icon("minus", L.viewZoomOut, AppCommand.zoomOut) { state.camera.scale(1 / 1.25) }
      Text(state.camera.zoom, format: .percent.precision(.fractionLength(0)))
        .font(.callout.monospacedDigit()).frame(minWidth: 48)
      icon("plus", L.viewZoomIn, AppCommand.zoomIn) { state.camera.scale(1.25) }
      Divider().frame(height: 16)
      icon("scope", L.viewResetCamera, AppCommand.zoomFit) { state.camera = OrbitCamera() }
    }
    .padding(4).glassEffect(.regular, in: Capsule())
  }

  private func icon(
    _ symbol: String, _ label: String, _ command: AppCommand? = nil, action: @escaping () -> Void
  ) -> some View {
    Button(action: action) {
      Image(systemName: symbol).frame(width: 28, height: 24).contentShape(Rectangle())
    }
    .buttonStyle(.plain)
    .help(command.map { L.cmdTip(action: label, shortcut: $0.label) } ?? label)
    .accessibilityLabel(Text(label))
  }
}

private struct ModelScene: NSViewRepresentable {
  let rig: MechanicsRig
  @Binding var camera: OrbitCamera
  let dark: Bool
  let changedParts: [String: Bool]
  let sample: PhysicsV1?
  let brushes: BrushLayer
  let previewDrive: BrushDrive
  let slow: Bool
  let reader: PhysicsHistory?
  let running: Bool

  func makeNSView(context: Context) -> ModelRenderer {
    ModelRenderer(rig: rig, camera: $camera, dark: dark, brushes: brushes)
  }

  func updateNSView(_ view: ModelRenderer, context: Context) {
    view.update(camera: camera, changedParts: changedParts, sample: sample,
      reader: reader, running: running, previewDrive: previewDrive, slow: slow)
  }

  static func dismantleNSView(_ view: ModelRenderer, coordinator: ()) { view.detach() }
}

/// Render on demand. A display link samples the newest complete snapshot
/// while the visible rig moves. Once it settles the history drain alone
/// watches for motion. No render-thread mutation or per-step SwiftUI work.
@MainActor private final class ModelRenderer: SCNView {
  private let rig: MechanicsRig
  private let stage: MechanicsStage
  private let brushes: BrushLayer
  private var previewDrive = BrushDrive.off
  private var previewRate = 1.0
  private var previewSeconds = (main: 0.0, side: 0.0)
  private var previewTime: CFTimeInterval?
  private var camera: Binding<OrbitCamera>
  private var lastCamera: OrbitCamera?
  private var reader: PhysicsHistory?
  private var link: CADisplayLink?
  private var lastMotion = 0.0

  init(rig: MechanicsRig, camera: Binding<OrbitCamera>, dark: Bool, brushes: BrushLayer) {
    self.brushes = brushes
    stage = MechanicsStage(robot: rig, dark: dark)
    self.rig = rig
    self.camera = camera
    super.init(frame: .zero, options: nil)
    scene = stage.scene
    pointOfView = stage.lens
    backgroundColor = .controlBackgroundColor
    antialiasingMode = .multisampling4X
    rendersContinuously = false
    isPlaying = false
  }

  override func layout() {
    super.layout()
    frameCamera()
  }

  private func frameCamera() {
    guard let lastCamera, bounds.width > 0, bounds.height > 0 else { return }
    stage.frame(lastCamera, aspect: bounds.width / bounds.height)
    needsDisplay = true
  }

  required init?(coder: NSCoder) { fatalError("Use init(rig:camera:)") }

  override func mouseDragged(with event: NSEvent) {
    camera.wrappedValue.orbit(-event.deltaX * 0.009, event.deltaY * 0.009)
  }

  override func scrollWheel(with event: NSEvent) {
    camera.wrappedValue.scale(exp(event.scrollingDeltaY * (event.hasPreciseScrollingDeltas ? 0.007 : 0.08)))
  }

  override func magnify(with event: NSEvent) { camera.wrappedValue.scale(1 + event.magnification) }

  override func viewDidMoveToWindow() {
    super.viewDidMoveToWindow()
    NotificationCenter.default.removeObserver(self, name: NSWindow.didChangeOcclusionStateNotification, object: nil)
    if let window {
      NotificationCenter.default.addObserver(self, selector: #selector(visibilityChanged),
        name: NSWindow.didChangeOcclusionStateNotification, object: window)
    }
    visibilityChanged()
  }

  override func viewDidHide() {
    super.viewDidHide()
    stop()
  }

  override func viewDidUnhide() {
    super.viewDidUnhide()
    visibilityChanged()
  }

  @objc private func visibilityChanged() {
    guard visible else { stop(); return }
    drawLatest()
  }

  private var visible: Bool { window?.occlusionState.contains(.visible) == true && !isHiddenOrHasHiddenAncestor }

  func detach() {
    previewDrive = .off
    reader = nil
    stop()
  }

  private func stop() {
    previewTime = nil
    link?.invalidate()
    link = nil
  }

  func update(camera: OrbitCamera, changedParts: [String: Bool], sample: PhysicsV1?,
    reader: PhysicsHistory?, running: Bool, previewDrive: BrushDrive, slow: Bool) {
    self.reader = reader
    self.previewDrive = previewDrive
    previewRate = slow ? 0.1 : 1
    if previewDrive == .off { previewTime = nil }
    if reader == nil && previewDrive == .off { stop() }
    if lastCamera != camera {
      lastCamera = camera
      frameCamera()
    }
    if rig.fit(changedParts) { needsDisplay = true }
    if reader == nil {
      let time = sample.map { brushes.brushTimes(at: $0) } ?? previewSeconds
      if rig.display(sample, running: running, time: time) { needsDisplay = true }
    }
    if link == nil && visible && (reader != nil || previewDrive != .off) { drawLatest() }
  }

  @objc private func displayFrame(_ link: CADisplayLink) { drawLatest() }

  private func drawLatest() {
    guard visible, previewDrive != .off || reader != nil else { stop(); return }
    let now = CACurrentMediaTime()
    var moved = false
    if previewDrive != .off {
      // Only a neutral preview advances on wall time. Live rotation uses
      // the same active spans and simulated ticks as the brush floor trace.
      if let previewTime {
        let dt = (now - previewTime) * previewRate
        if previewDrive.main { previewSeconds.main += dt }
        if previewDrive.side { previewSeconds.side += dt }
      }
      previewTime = now
      moved = rig.display(nil, running: false, time: previewSeconds)
    } else if let frame = reader?.newest(), frame.model == rig.profile {
      moved = rig.display(frame, running: true, time: brushes.brushTimes(at: frame))
    }
    if previewDrive.needsFrames(changed: moved) {
      if moved { needsDisplay = true }
      lastMotion = now
      if link == nil {
        let clock = displayLink(target: self, selector: #selector(displayFrame(_:)))
        clock.add(to: .main, forMode: .common)
        link = clock
      }
    } else if now - lastMotion > PoseSource.quiet {
      stop()
    }
  }
}
