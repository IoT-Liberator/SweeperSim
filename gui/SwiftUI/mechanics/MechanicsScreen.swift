// SPDX-License-Identifier: Apache-2.0
import QuartzCore
import SceneKit
import SwiftUI

private enum L {
  static let preview = String(localized: "Model preview")
  static let neutral = String(localized: "Neutral pose")
  static let live = String(localized: "Live")
  static let paused = String(localized: "Paused")
  static let last = String(localized: "Last pose")
  static let unavailable = String(localized: "The robot model could not be read.")
  static let unknown = String(localized: "Unknown model")
  static let subject = String(localized: "Show in Mechanics")
  static let robot = String(localized: "Robot")
  static let pair = String(localized: "Robot & dock")
  static let dock = String(localized: "Dock")
  static let dockDescription = String(localized: "Charging dock preview")
  static let underside = String(localized: "Underside")
  static let top = String(localized: "Top")
  static let plate = String(localized: "Label")
  static let main = String(localized: "Main brush")
  static let side = String(localized: "Side brush")
  static let slow = String(localized: "Slow motion · 0.1×")
  static let estimated = String(localized: "Brush motion · estimated")
  static let joints = String(localized: "Joint positions")
  static let left = String(localized: "Rotate left")
  static let right = String(localized: "Rotate right")
  static let up = String(localized: "Tilt up")
  static let down = String(localized: "Tilt down")
  static let zoomOut = String(localized: "Zoom out")
  static let zoomIn = String(localized: "Zoom in")
  static let reset = String(localized: "Reset camera")
  static let hint = String(localized: "Drag to orbit · Scroll or pinch to zoom")
  static let description = String(localized: "3D robot mechanics")
  static let sides = String(localized: "Side brushes")
  static let leftWheel = String(localized: "Left wheel")
  static let rightWheel = String(localized: "Right wheel")
  static let leftSpring = String(localized: "Left suspension")
  static let rightSpring = String(localized: "Right suspension")
  static let swivel = String(localized: "Castor swivel")
  static let roller = String(localized: "Castor roller")
  static let bumper = String(localized: "Bumper")
  static let cap = String(localized: "Scanner cap")
  static let lidar = String(localized: "LiDAR")
}

private extension MechanicsModel {
  var title: String {
    switch self {
    case .s50: Strings.robotName
    case .s6Pure: String(localized: "Roborock S6 Pure")
    case .mjstg1: String(localized: "Xiaomi Mijia G1 (MJSTG1)")
    }
  }
}

struct MechanicsScreen: View {
  @ObservedObject var run: LinuxRun
  @ObservedObject private var history: PhysicsHistory
  @Environment(\.colorScheme) private var scheme
  @State private var preview: MechanicsModel?
  @State private var camera = OrbitCamera()
  @State private var spinning = BrushDrive(main: true, side: true)
  @State private var slow = false
  @State private var subject = MechanicsSubject.pair
  @State private var showJoints = false
  @State private var rig: MechanicsRig?

  init(run: LinuxRun) {
    self.run = run
    history = run.physics
  }

  /// Follow the model in the sample, including after stopping. Other SDFs
  /// are available for inspection at rest, never animated with another
  /// model's data.
  private var model: MechanicsModel? {
    if !run.running, let preview { return preview }
    if let frame = history.latest { return MechanicsModel(rawValue: frame.model) }
    return run.robot.model
  }

  private var sample: PhysicsV1? {
    guard let frame = history.latest, frame.model == model?.rawValue else { return nil }
    return frame
  }

  private var brushPreview: Bool {
    subject != .dock && !run.running && sample == nil
  }

  private var status: String {
    if subject == .dock { return L.dockDescription }
    guard sample != nil else { return run.running ? Strings.noSignal : L.neutral }
    guard run.running else { return L.last }
    return run.paused ? L.paused : L.live
  }

  var body: some View {
    ZStack {
      Theme.panel
      if let rig, rig.modelID == model {
        MechanicsScene(rig: rig, camera: $camera, dark: scheme == .dark, subject: subject,
          sample: sample, brushes: run.brushes,
          previewDrive: brushPreview && !camera.label ? spinning : .off, slow: slow,
          reader: subject != .dock && run.running && !run.paused && sample != nil ? run.physicsReader : nil,
          running: run.running && !run.paused)
          .id(ObjectIdentifier(rig))
          .accessibilityElement(children: .ignore)
          .accessibilityLabel(Text(subject == .dock ? L.dockDescription : L.description))
          .accessibilityValue(Text(status))
          .accessibilityHint(Text(L.hint))
      } else {
        ContentUnavailableView(model == nil ? L.unknown : L.unavailable, systemImage: "cube")
      }
      VStack(spacing: 8) {
        HStack(spacing: 12) {
          HStack(spacing: 10) {
            if run.running {
              Text(model?.title ?? L.unknown).font(.headline)
            } else {
              Picker(L.preview, selection: Binding(get: { model }, set: { preview = $0 })) {
                if model == nil { Text(L.unknown).tag(nil as MechanicsModel?) }
                ForEach(MechanicsModel.allCases, id: \.self) { robot in
                  Text(robot.title).tag(Optional(robot))
                }
              }
              .labelsHidden().fixedSize().accessibilityLabel(Text(L.preview))
            }
            Text(status).font(.callout).foregroundStyle(.secondary)
          }
          .padding(8).glassEffect(.regular, in: Capsule())
          Picker(L.subject, selection: $subject) {
            Text(L.robot).tag(MechanicsSubject.robot)
            Text(L.pair).tag(MechanicsSubject.pair)
            Text(L.dock).tag(MechanicsSubject.dock)
          }
          .labelsHidden().pickerStyle(.segmented).fixedSize()
          if subject != .dock {
            Button(L.joints) { showJoints.toggle() }
              .popover(isPresented: $showJoints) { positions }
          }
          Spacer(minLength: 0)
          controls
        }
        Spacer(minLength: 0)
        HStack {
          HStack(spacing: 10) {
            Button(L.top) { camera = .overhead(subject, underside: false) }
            Button(L.underside) { camera = .overhead(subject, underside: true) }
            if model == .s50 && subject != .dock && S50Underside.artwork != nil {
              Button(L.plate) {
                subject = .robot
                camera = OrbitCamera(yaw: 0, elevation: -.pi / 2, zoom: 6, label: true)
              }
            }
          }
          if brushPreview, let rig, !camera.label {
            brushControl(L.main, $spinning.main, rig.mainRPM)
            brushControl(model == .mjstg1 ? L.sides : L.side, $spinning.side, rig.sideRPM)
            Toggle(L.slow, isOn: $slow).toggleStyle(ChipToggleStyle(symbol: "tortoise"))
          } else if subject != .dock, run.running, !run.paused, let sample,
            run.brushes.moving(at: sample) {
            Label(L.estimated, systemImage: "arrow.triangle.2.circlepath")
          }
          Spacer()
          if subject != .dock, let s = sample, s.hasHead {
            Label(String(format: "%.1f rpm", s.rpm), systemImage: s.spinning ? "arrow.clockwise" : "stop.circle")
              .monospacedDigit().accessibilityLabel(Text(L.lidar)).accessibilityValue(Text(String(format: "%.1f rpm", s.rpm)))
            Spacer()
          }
          Text(L.hint)
        }
        .font(.callout).foregroundStyle(.secondary)
      }
      .padding(12)
    }
    .onChange(of: run.running) { _, running in if running { preview = nil } }
    .onChange(of: run.robot) { preview = nil }
    .onChange(of: model, initial: true) { _, _ in
      if camera.label { camera = .overhead(.robot, underside: true) }
      load()
    }
    .onChange(of: subject) { _, target in
      if target == .robot && camera.label { return }
      if abs(camera.elevation) == .pi / 2 {
        camera = .overhead(target, underside: camera.elevation < 0)
      } else {
        camera.zoom = 1
      }
    }
    .onChange(of: scheme) { _, _ in load() }
  }

  private func brushControl(_ title: String, _ active: Binding<Bool>, _ rpm: Double) -> some View {
    Toggle(isOn: active) {
      HStack(spacing: 5) {
        Text(title)
        Text(String(format: "%.0f rpm", rpm)).monospacedDigit()
      }
    }
    .toggleStyle(ChipToggleStyle(symbol: "arrow.triangle.2.circlepath"))
  }

  private func load() {
    guard let model, let url = Bundle.main.url(forResource: "robot", withExtension: "sdf", subdirectory: "robots/\(model.file)")
    else { rig = nil; return }
    guard let library = ViewRuntime.bundled else { rig = nil; return }
    rig = try? MechanicsRig(url: url, dark: scheme == .dark, library: library)
  }

  private var controls: some View {
    HStack(spacing: 2) {
      icon("rotate.left", L.left) { camera.orbit(-.pi / 8, 0) }
      icon("rotate.right", L.right) { camera.orbit(.pi / 8, 0) }
      icon("chevron.up", L.up) { camera.orbit(0, .pi / 8) }
      icon("chevron.down", L.down) { camera.orbit(0, -.pi / 8) }
      Divider().frame(height: 16)
      icon("minus", L.zoomOut) { camera.scale(1 / 1.25) }
      Text(camera.zoom, format: .percent.precision(.fractionLength(0)))
        .font(.callout.monospacedDigit()).frame(minWidth: 48)
      icon("plus", L.zoomIn) { camera.scale(1.25) }
      Divider().frame(height: 16)
      icon("scope", L.reset) { camera = OrbitCamera() }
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
      Text(L.joints).font(.headline)
      if let s = sample {
        KeyValueRow(key: L.leftWheel, value: degrees(s.angleL))
        KeyValueRow(key: L.rightWheel, value: degrees(s.angleR))
        KeyValueRow(key: L.leftSpring, value: mm(s.suspensionL))
        KeyValueRow(key: L.rightSpring, value: mm(s.suspensionR))
        KeyValueRow(key: L.swivel, value: degrees(s.swivel))
        KeyValueRow(key: L.roller, value: s.hasRoller ? degrees(s.roller) : nil)
        KeyValueRow(key: L.bumper, value: mm(s.bumper))
        if rig?.scanner != nil {
          KeyValueRow(key: L.cap, value: s.hasCap ? mm(s.cap) : nil)
          KeyValueRow(key: L.lidar, value: s.hasHead ? degrees(s.head) : nil)
        }
      } else {
        NoSignal()
      }
    }
    .padding().frame(width: 300)
  }

  private func degrees(_ radians: Double) -> String {
    String(format: "%.1f°", radians.remainder(dividingBy: 2 * .pi) * 180 / .pi)
  }

  private func mm(_ metres: Double) -> String { String(format: "%+.2f mm", metres * 1_000) }
}

private struct MechanicsScene: NSViewRepresentable {
  let rig: MechanicsRig
  @Binding var camera: OrbitCamera
  let dark: Bool
  let subject: MechanicsSubject
  let sample: PhysicsV1?
  let brushes: BrushLayer
  let previewDrive: BrushDrive
  let slow: Bool
  let reader: PhysicsReader?
  let running: Bool

  func makeNSView(context: Context) -> MechanicsRenderer {
    MechanicsRenderer(rig: rig, camera: $camera, dark: dark, brushes: brushes)
  }

  func updateNSView(_ view: MechanicsRenderer, context: Context) {
    view.update(camera: camera, subject: subject, sample: sample,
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
  private var reader: PhysicsReader?
  private var link: CADisplayLink?
  private var lastMotion = 0.0

  init(rig: MechanicsRig, camera: Binding<OrbitCamera>, dark: Bool, brushes: BrushLayer) {
    self.brushes = brushes
    stage = MechanicsStage(rig: rig, dark: dark)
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

  func update(camera: OrbitCamera, subject: MechanicsSubject, sample: PhysicsV1?,
    reader: PhysicsReader?, running: Bool, previewDrive: BrushDrive, slow: Bool) {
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
    } else if let frame = reader?.read(), frame.model == rig.modelID.rawValue {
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
