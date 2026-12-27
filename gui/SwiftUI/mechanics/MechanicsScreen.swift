// SPDX-License-Identifier: Apache-2.0
import QuartzCore
import SceneKit
import SwiftUI

struct MechanicsScreen: View {
  let run: RobotRun
  @ObservedObject private var history: PhysicsHistory
  @Environment(\.colorScheme) private var scheme
  @State private var preview: RobotChoice?
  @State private var camera = OrbitCamera()
  @State private var spinning = BrushDrive(main: true, side: true)
  @State private var slow = false
  @State private var chosenSubject = MechanicsSubject.pair
  @State private var showJoints = false
  @State private var rig: MechanicsRig?
  /// The robot `rig` was read for, and whether reading it failed.
  @State private var loaded: String?
  @State private var failed = false

  init(run: RobotRun) {
    self.run = run
    history = run.physics
  }

  /// The session's robot; at rest, any other can be looked at, never animated
  /// with another robot's samples.
  private var shown: RobotChoice { run.running ? run.robot : preview ?? run.robot }

  private var choices: [RobotChoice] {
    RobotChoice.all + (run.robot.file == nil ? [] : [run.robot])
  }

  private var subject: MechanicsSubject {
    rig?.station == nil ? .robot : chosenSubject
  }

  private var sample: PhysicsV1? {
    guard shown == run.robot, let frame = history.latest, frame.model == rig?.profile else { return nil }
    return frame
  }

  private var brushPreview: Bool {
    subject != .dock && !run.running && sample == nil
  }

  private var status: String {
    if subject == .dock { return L.mechDockPreview }
    guard sample != nil else { return run.running ? L.sensorValueNoSignal : L.mechNeutral }
    guard run.running else { return L.mechLast }
    return run.paused ? L.phasePaused : L.mechLive
  }

  var body: some View {
    ZStack {
      Theme.panel
      if let rig, loaded == shown.value {
        MechanicsScene(rig: rig, camera: $camera, dark: scheme == .dark, subject: subject,
          changedParts: shown == run.robot ? run.changedParts : [:],
          sample: sample, brushes: run.brushes,
          previewDrive: brushPreview && !camera.label ? spinning : .off, slow: slow,
          reader: subject != .dock && run.running && !run.paused && sample != nil ? run.snapshots : nil,
          running: run.running && !run.paused)
          .id(ObjectIdentifier(rig))
          .accessibilityElement(children: .ignore)
          .accessibilityLabel(Text(subject == .dock ? L.mechDockPreview : L.mechView3d))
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
              Picker(L.mechPreview, selection: Binding(get: { shown }, set: { preview = $0 == run.robot ? nil : $0 })) {
                ForEach(choices, id: \.self) { robot in
                  Text(robot.title).tag(robot)
                }
              }
              .labelsHidden().fixedSize().accessibilityLabel(Text(L.mechPreview))
            }
            Text(status).font(.callout).foregroundStyle(.secondary)
          }
          .padding(8).glassEffect(.regular, in: Capsule())
          Picker(L.mechSubject, selection: Binding(get: { subject }, set: { chosenSubject = $0 })) {
            Text(L.mechRobot).tag(MechanicsSubject.robot)
            Text(L.mechRobotAndDock).tag(MechanicsSubject.pair)
            Text(L.mechDock).tag(MechanicsSubject.dock)
          }
          .labelsHidden().pickerStyle(.segmented).fixedSize().disabled(rig?.station == nil)
          if subject != .dock {
            Button(L.mechJoints) { showJoints.toggle() }
              .popover(isPresented: $showJoints) { positions }
          }
          Spacer(minLength: 0)
          controls
        }
        Spacer(minLength: 0)
        HStack {
          HStack(spacing: 10) {
            Button(L.mechTop) { camera = .overhead(subject, underside: false) }
            Button(L.mechUnderside) { camera = .overhead(subject, underside: true) }
            if rig?.plate != nil && subject != .dock && RatingPlate.artwork != nil {
              Button(L.mechLabel) {
                chosenSubject = .robot
                camera = OrbitCamera(yaw: 0, elevation: -.pi / 2, zoom: 6, label: true)
              }
            }
          }
          if brushPreview, let rig, !camera.label {
            brushControl(L.mechMainBrush, $spinning.main, rig.mainRPM)
            brushControl(rig.sideBrushes == 2 ? L.mechSideBrushes : L.mechSideBrush, $spinning.side, rig.sideRPM)
            Toggle(L.mechSlowMotion, isOn: $slow).toggleStyle(ChipToggleStyle(symbol: "tortoise"))
          } else if subject != .dock, run.running, !run.paused, let sample,
            run.brushes.moving(at: sample) {
            Label(L.mechEstimatedMotion, systemImage: "arrow.triangle.2.circlepath")
          }
          Spacer()
          if subject != .dock, let s = sample, s.hasHead {
            Label(Units.rpm(s.rpm) + " rpm", systemImage: s.spinning ? "arrow.clockwise" : "stop.circle")
              .monospacedDigit().accessibilityLabel(Text(L.sensorLidar)).accessibilityValue(Text(Units.rpm(s.rpm) + " rpm"))
            Spacer()
          }
          Text(L.viewHint)
        }
        .font(.callout).foregroundStyle(.secondary)
      }
      .padding(12)
    }
    .onChange(of: run.running) { _, running in if running { preview = nil } }
    .onChange(of: run.robot) { preview = nil }
    .onChange(of: shown.value) {
      if camera.label { camera = .overhead(.robot, underside: true) }
    }
    .task(id: "\(shown.value) \(scheme) \(run.robotReadings)") { await load() }
    .onChange(of: subject) { _, target in
      if target == .robot && camera.label { return }
      if abs(camera.elevation) == .pi / 2 {
        camera = .overhead(target, underside: camera.elevation < 0)
      } else {
        camera.zoom = 1
      }
    }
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
      icon("rotate.left", L.viewRotateLeft) { camera.orbit(-.pi / 8, 0) }
      icon("rotate.right", L.viewRotateRight) { camera.orbit(.pi / 8, 0) }
      icon("chevron.up", L.viewTiltUp) { camera.orbit(0, .pi / 8) }
      icon("chevron.down", L.viewTiltDown) { camera.orbit(0, -.pi / 8) }
      Divider().frame(height: 16)
      icon("minus", L.viewZoomOut) { camera.scale(1 / 1.25) }
      Text(camera.zoom, format: .percent.precision(.fractionLength(0)))
        .font(.callout.monospacedDigit()).frame(minWidth: 48)
      icon("plus", L.viewZoomIn) { camera.scale(1.25) }
      Divider().frame(height: 16)
      icon("scope", L.viewResetCamera) { camera = OrbitCamera() }
    }
    .padding(4).glassEffect(.regular, in: Capsule())
  }

  private func icon(_ symbol: String, _ label: String, action: @escaping () -> Void) -> some View {
    Button(action: action) {
      Image(systemName: symbol).frame(width: 28, height: 24).contentShape(Rectangle())
    }
    .buttonStyle(.plain).help(label).accessibilityLabel(Text(label))
  }

  /// Text equivalent of the 3D view, updated with the UI's regular drain.
  private var positions: some View {
    VStack(alignment: .leading, spacing: 8) {
      Text(L.mechJoints).font(.headline)
      if let s = sample {
        KeyValueRow(key: L.mechLeftWheel, value: degrees(s.angleL))
        KeyValueRow(key: L.mechRightWheel, value: degrees(s.angleR))
        KeyValueRow(key: L.mechLeftSuspension, value: mm(s.suspensionL))
        KeyValueRow(key: L.mechRightSuspension, value: mm(s.suspensionR))
        KeyValueRow(key: L.mechCastorSwivel, value: degrees(s.swivel))
        KeyValueRow(key: L.mechCastorRoller, value: s.hasRoller ? degrees(s.roller) : nil)
        KeyValueRow(key: L.sensorBumper, value: mm(s.bumper))
        if rig?.hasScanner == true {
          KeyValueRow(key: L.mechScannerCap, value: s.hasCap ? mm(s.cap) : nil)
          KeyValueRow(key: L.sensorLidar, value: s.hasHead ? degrees(s.head) : nil)
        }
      } else {
        NoSignal()
      }
    }
    .padding().frame(width: 300)
  }

  private func degrees(_ radians: Double) -> String { Units.degrees(radians) + "°" }

  private func mm(_ metres: Double) -> String { Units.fixed(metres * 1_000, 2, signed: true) + " mm" }
}

private struct MechanicsScene: NSViewRepresentable {
  let rig: MechanicsRig
  @Binding var camera: OrbitCamera
  let dark: Bool
  let subject: MechanicsSubject
  let changedParts: [String: Bool]
  let sample: PhysicsV1?
  let brushes: BrushLayer
  let previewDrive: BrushDrive
  let slow: Bool
  let reader: Snapshots?
  let running: Bool

  func makeNSView(context: Context) -> MechanicsRenderer {
    MechanicsRenderer(rig: rig, camera: $camera, dark: dark, brushes: brushes)
  }

  func updateNSView(_ view: MechanicsRenderer, context: Context) {
    view.update(camera: camera, subject: subject, changedParts: changedParts, sample: sample,
      reader: reader, running: running, previewDrive: previewDrive, slow: slow)
  }

  static func dismantleNSView(_ view: MechanicsRenderer, coordinator: ()) { view.detach() }
}

/// Render on demand. A display link samples the newest complete snapshot
/// while the visible rig moves. Once it settles the history drain alone
/// watches for motion. No render-thread mutation or per-step SwiftUI work.
@MainActor private final class MechanicsRenderer: SCNView {
  private let rig: MechanicsRig
  private let stage: MechanicsStage
  private let brushes: BrushLayer
  private var previewDrive = BrushDrive.off
  private var previewRate = 1.0
  private var previewSeconds = (main: 0.0, side: 0.0)
  private var previewTime: CFTimeInterval?
  private var subject = MechanicsSubject.robot
  private var camera: Binding<OrbitCamera>
  private var lastCamera: OrbitCamera?
  private var reader: Snapshots?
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
    stage.frame(lastCamera, subject, aspect: bounds.width / bounds.height)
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

  func update(camera: OrbitCamera, subject: MechanicsSubject, changedParts: [String: Bool], sample: PhysicsV1?,
    reader: Snapshots?, running: Bool, previewDrive: BrushDrive, slow: Bool) {
    self.reader = reader
    self.previewDrive = previewDrive
    previewRate = slow ? 0.1 : 1
    if previewDrive == .off { previewTime = nil }
    if reader == nil && previewDrive == .off { stop() }
    if lastCamera != camera || self.subject != subject {
      lastCamera = camera
      self.subject = subject
      frameCamera()
    }
    if rig.fit(changedParts) { needsDisplay = true }
    if subject == .dock { return }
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
    } else if let frame = reader?.physics, frame.model == rig.profile {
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
