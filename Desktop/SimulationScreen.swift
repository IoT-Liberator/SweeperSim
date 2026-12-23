// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The Simulation screen: the scene with its overlays above, the resizable
/// dock below. The right column is the window's inspector.
struct SimulationScreen: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  private let minDock = 120.0
  @State private var dragStart: Double?

  var body: some View {
    GeometryReader { geometry in
      let dock = min(max(ui.dockHeight, minDock), max(minDock, geometry.size.height * 0.7))
      VStack(spacing: 0) {
        ScenePane(ui: ui, run: run, lens: ui.lens)
        handle(maxHeight: geometry.size.height * 0.7)
        DockView(ui: ui, run: run).frame(height: dock)
      }
    }
  }

  private enum L {
    static let resize = String(localized: "Resize the dock")
  }

  /// The divider above the dock. Dragging it, or adjusting it from the
  /// keyboard or a screen reader, sets the dock height, which is remembered.
  private func handle(maxHeight: Double) -> some View {
    ZStack {
      Divider()
      Color.clear.frame(height: 9).contentShape(Rectangle())
    }
    .frame(height: 9)
    .pointerStyle(.rowResize)
    .gesture(
      DragGesture(minimumDistance: 1, coordinateSpace: .global)
        .onChanged { drag in
          let start = dragStart ?? ui.dockHeight
          dragStart = start
          ui.dockHeight = min(max(start - drag.translation.height, minDock), maxHeight)
        }
        .onEnded { _ in dragStart = nil }
    )
    .accessibilityElement()
    .accessibilityLabel(Text(L.resize))
    .accessibilityValue(Text("\(Int(ui.dockHeight)) points"))
    .accessibilityAdjustableAction { direction in
      let step = 24.0
      switch direction {
      case .increment: ui.dockHeight = min(ui.dockHeight + step, maxHeight)
      case .decrement: ui.dockHeight = max(ui.dockHeight - step, minDock)
      @unknown default: break
      }
    }
  }
}

// MARK: - The scene

private enum SceneText {
  static let loading = String(localized: "Loading the scene…")
  static let noScene = String(localized: "No scene loaded")
  static let top = String(localized: "Top")
  static let isometric = String(localized: "Isometric")
  static let view = String(localized: "View")
  static let trail = String(localized: "Trail")
  static let mainBrush = String(localized: "Main brush")
  static let sideBrush = String(localized: "Side brush")
  static let brushEstimate = String(localized: "Brush estimates · Clean or Spot + motion")
  static let sideSample = String(localized: "Side arcs · one point per brush at nominal rpm")
  static let brushSource = String(
    localized: "The engine reports no brush motor signals. Marks follow movement after an acknowledged Clean or Spot request. SIL uses queued keys. Dock stops the marks.")
  static let mainTip = String(localized: "The green band shows the model’s main brush width and position.")
  static let sideTip = String(
    localized: "Each arc traces one point on the sweep radius at the model’s normal speed. It starts at +X and sweeps towards the centre for illustration. Direction, phase and actual speed are estimated.")
  static let mainMissing = String(localized: "This model has no available main brush geometry.")
  static let sideMissing = String(localized: "This model lacks side brush geometry or normal speed.")
  static let lidar = String(localized: "Lidar")
  static let contacts = String(localized: "Contacts")
  static let zones = String(localized: "Zones")
  static let layers = String(localized: "Layers")
  static let contactsTip = String(localized: "Contact markers need contact events from the engine, which does not report them yet.")
  static let zonesTip = String(localized: "Cleaned zones are not reported by the engine yet.")
  static let zoomOut = String(localized: "Zoom out")
  static let zoomIn = String(localized: "Zoom in")
  static let zoomReset = String(localized: "Show the whole house")
  static let centre = String(localized: "Centre on robot")
  static let stopFollowing = String(localized: "Stop following the robot")
  static let rotateLeft = String(localized: "Rotate left")
  static let rotateRight = String(localized: "Rotate right")
  static let mapTip = String(
    localized: "The map the robot's own application builds (SLAM), read from its memory every two seconds of simulated time.")
  static let collapse = String(localized: "Hide the robot map")
  static let expand = String(localized: "Show the robot map")
  static let dock = String(localized: "Dock")
}

struct ScenePane: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun
  @ObservedObject var lens: SceneCamera
  @GestureState private var drag = CGSize.zero
  @GestureState private var pinch: CGFloat = 1
  /// Where the robot, the follow camera and the scanner's beam are drawn from.
  @State private var source = PoseSource()

  private func clampZoom(_ z: Double) -> Double { min(6, max(0.65, z)) }

  private var pose: [Double]? {
    if let p = run.livePose { return [p.x, p.y, p.yaw] }
    return nil
  }

  /// Freeze the view where the render loop last put it. The POSE sample
  /// alone can be several frames behind the robot on screen.
  private var displayedCentre: SIMD2<Double>? {
    guard let p = run.livePose else { return nil }
    return source.presented.map { SIMD2($0.x, $0.y) } ?? SIMD2(p.x, p.y)
  }

  var body: some View {
    ZStack {
      sceneLayer.ignoresSafeArea(.container, edges: .top)
      overlays
    }
    .background(Theme.window)
    .onChange(of: ui.plan?.source) {
      // A point frozen in one house has no meaning in another.
      if lens.fixedCentre != nil { lens.showWholeHouse() }
    }
  }

  // MARK: Scene

  @ViewBuilder private var sceneLayer: some View {
    if let plan = ui.plan {
      GeometryReader { proxy in
        let _ = source.attach(run.truth)
        let _ = source.push(pose, scene: "\(plan.source) \(run.robot.rawValue)")
        let at = pose ?? plan.start
        let camera = MapCamera(
          plan: plan, size: proxy.size, pose: at, quarter: lens.quarter, overhead: lens.overhead,
          zoom: clampZoom(lens.zoom * pinch),
          pan: CGSize(width: lens.pan.width + drag.width, height: lens.pan.height + drag.height),
          follow: lens.follow && pose != nil, fixedCentre: lens.fixedCentre)
        let history = ScanHistory()
        let _ = history.setTrail(run.poseTrail)
        let _ = history.setBeams(run.scanBeams)
        ZStack {
          HouseScene(
            plan: plan, camera: camera, pose: at, history: history,
            emitted: history.last?.tick ?? 0,
            showRays: ui.showLidar, showHits: ui.showLidar, showTrail: ui.showTrail,
            followsAppearance: true, active: ui.screen == .simulation, source: source,
            softReader: run.physicsReader, lensHeight: (try? ui.robot.get())?.lidar.zM,
            robotModel: run.robot.model,
            robotMap: ui.showRobotMap ? .init(model: run.robotMap, revision: run.robotMapRevision) : nil,
            brushes: run.brushes, showMainBrush: ui.showMainBrush, showSideBrush: ui.showSideBrush
          )
          .id(run.robot)
          .frame(width: proxy.size.width, height: proxy.size.height)
          .allowsHitTesting(false)
          if let dock = plan.dock {
            FollowShift(source: source, camera: camera, sample: at) { shifted in
              Label(SceneText.dock, systemImage: "bolt.fill")
                .font(.caption.weight(.semibold)).padding(.horizontal, 6).padding(.vertical, 3)
                .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 6))
                .position(shifted.project(dock[0], dock[1], 0.1))
                .allowsHitTesting(false)
            }
          }
          // The robot's room numbers, where the dock's label is drawn too.
          if ui.showRobotMap, let rooms = run.robotMap.rooms, let fit = run.robotMap.fit {
            FollowShift(source: source, camera: camera, sample: at) { shifted in
              ForEach(rooms.labels, id: \.id) { label in
                let at = fit.scene(rooms.centreMM(label))
                Text("\(label.id)").font(.caption.weight(.bold).monospacedDigit())
                  .padding(.horizontal, 6).padding(.vertical, 3)
                  .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 6))
                  .position(shifted.project(at.x, at.y, 0.1))
                  .accessibilityLabel(Text("\(RobotMapText.rooms) \(label.id)"))
              }
              .allowsHitTesting(false)
            }
          }
          Color.clear.contentShape(Rectangle())
            .gesture(
              DragGesture(minimumDistance: 3)
                .updating($drag) { value, state, _ in state = value.translation }
                .onChanged { _ in
                  if lens.follow { lens.setFollow(false, at: displayedCentre) }
                }
                .onEnded { value in
                  lens.pan.width += value.translation.width
                  lens.pan.height += value.translation.height
                }
            )
            .simultaneousGesture(
              MagnificationGesture()
                .updating($pinch) { value, state, _ in state = value }
                .onEnded { lens.zoom = clampZoom(lens.zoom * $0) }
            )
            .accessibilityElement()
            .accessibilityLabel(Text(sceneDescription))
            .accessibilityAddTraits(.isImage)
        }
        .clipped()
      }
      .backgroundExtensionEffect()
    } else if let problem = ui.planProblem {
      ContentUnavailableView {
        Label(SceneText.noScene, systemImage: "house.slash")
      } description: {
        Text(problem)
      } actions: {
        Button(Strings.openScene) { ui.scenes.chooseFile() }
          .disabled(!ui.canChangeScene)
        Button(Strings.chooseRobot) { ui.showSettings = true }
      }
    } else {
      ProgressView(SceneText.loading).frame(maxWidth: .infinity, maxHeight: .infinity)
    }
  }

  private var sceneDescription: String {
    let view = lens.overhead ? SceneText.top : SceneText.isometric
    let where_: String
    if let p = run.livePose {
      where_ = String(format: "X %.2f m, Y %.2f m, yaw %.1f°", p.x, p.y, p.yaw * 180 / .pi)
    } else {
      where_ = "X, Y, yaw: " + Strings.noSignal
    }
    return String(localized: "House scene, \(view) view. Robot: \(where_).")
  }

  // MARK: Overlays

  private var overlays: some View {
    VStack(spacing: 0) {
      HStack(alignment: .top, spacing: 12) {
        VStack(alignment: .leading, spacing: 8) {
          HUD(ui: ui, run: run)
          layerChips
          if ui.showMainBrush || ui.showSideBrush { brushLegend }
          if ui.showRobotMap && run.robotMap.fit == nil {
            Label(RobotMapText.alignment(run.robotMap), systemImage: "map")
              .font(.caption).foregroundStyle(.secondary)
              .padding(.horizontal, 8).padding(.vertical, 4)
              .glassEffect(.regular, in: Capsule())
          }
        }
        Spacer(minLength: 0)
        VStack(alignment: .trailing, spacing: 8) {
          viewPicker
          zoomControls
        }
      }
      Spacer(minLength: 0)
      HStack(alignment: .bottom) {
        RobotMapInset(ui: ui, run: run)
        Spacer(minLength: 0)
      }
    }
    .padding(12)
  }

  private var layerChips: some View {
    GlassEffectContainer(spacing: 6) {
      ViewThatFits(in: .horizontal) {
        HStack(spacing: 6) {
          trackLayers
          otherLayerChips
        }
        .toggleStyle(ChipToggleStyle()).fixedSize()
        .padding(4).glassEffect(.regular, in: Capsule())
        VStack(alignment: .leading, spacing: 6) {
          HStack(spacing: 6) { trackLayers }
            .padding(4).glassEffect(.regular, in: Capsule())
          HStack(spacing: 6) { otherLayerChips }
            .padding(4).glassEffect(.regular, in: Capsule())
        }
        .toggleStyle(ChipToggleStyle()).fixedSize()
        Menu(SceneText.layers) {
          trackLayers
          otherLayers
          mapLayer
        }
        .menuStyle(.borderlessButton).fixedSize()
        .padding(.horizontal, 10).frame(minHeight: 32).glassEffect(.regular, in: Capsule())
      }
    }
    .accessibilityElement(children: .contain)
    .accessibilityLabel(Text(SceneText.layers))
  }

  @ViewBuilder private var trackLayers: some View {
    let main = ui.brushControls?.main == true
    let side = ui.brushControls?.side == true
    let mainTip = main ? "\(SceneText.mainTip)\n\(SceneText.brushSource)" : SceneText.mainMissing
    let sideTip = side ? "\(SceneText.sideTip)\n\(SceneText.brushSource)" : SceneText.sideMissing
    Toggle(SceneText.trail, isOn: $ui.showTrail)
    Toggle(SceneText.mainBrush, isOn: $ui.showMainBrush)
      .disabled(!main).help(mainTip).accessibilityHint(Text(mainTip))
    Toggle(SceneText.sideBrush, isOn: $ui.showSideBrush)
      .disabled(!side).help(sideTip).accessibilityHint(Text(sideTip))
  }

  @ViewBuilder private var otherLayers: some View {
    Toggle(SceneText.lidar, isOn: $ui.showLidar)
    Toggle(SceneText.contacts, isOn: .constant(false)).disabled(true).help(SceneText.contactsTip)
    Toggle(SceneText.zones, isOn: .constant(false)).disabled(true).help(SceneText.zonesTip)
  }

  private var mapLayer: some View {
    Toggle(RobotMapText.robotMap, isOn: $ui.showRobotMap)
      .help("\(RobotMapText.overlayTip)\n\(RobotMapText.alignment(run.robotMap))")
  }

  @ViewBuilder private var otherLayerChips: some View {
    otherLayers
    mapLayer.toggleStyle(ChipToggleStyle(tint: Theme.linuxDomain))
  }

  private var brushLegend: some View {
    VStack(alignment: .leading, spacing: 3) {
      Text(SceneText.brushEstimate).fontWeight(.semibold)
      if ui.showMainBrush {
        Label { Text(SceneText.mainBrush) } icon: {
          Image(systemName: "rectangle.fill").foregroundStyle(Theme.ok)
        }
      }
      if ui.showSideBrush { Label(SceneText.sideSample, systemImage: "scribble") }
    }
    .font(.caption).fixedSize(horizontal: false, vertical: true)
    .padding(.horizontal, 8).padding(.vertical, 5)
    .glassEffect(.regular, in: RoundedRectangle(cornerRadius: 10))
    .accessibilityElement(children: .combine)
    .help(SceneText.brushSource)
  }

  private var viewPicker: some View {
    Picker(SceneText.view, selection: $lens.overhead) {
      Text(SceneText.top).tag(true)
      Text(SceneText.isometric).tag(false)
    }
    .pickerStyle(.segmented).labelsHidden().frame(width: 190)
    .padding(4).glassEffect(.regular, in: Capsule())
    .onChange(of: lens.overhead) { lens.pan = .zero }
  }

  private var zoomControls: some View {
    HStack(spacing: 2) {
      if !lens.overhead {
        iconButton("rotate.left", SceneText.rotateLeft) {
          lens.quarter = (lens.quarter + 3) % 4
          lens.pan = .zero
        }
        iconButton("rotate.right", SceneText.rotateRight) {
          lens.quarter = (lens.quarter + 1) % 4
          lens.pan = .zero
        }
        Divider().frame(height: 16)
      }
      iconButton("minus", SceneText.zoomOut) { lens.zoom = clampZoom(lens.zoom / 1.3) }
      Button(action: lens.showWholeHouse) {
        Text("\(Int((lens.zoom * 100).rounded()))%").font(.callout.monospacedDigit())
          .frame(minWidth: 44, minHeight: 24)
      }
      .buttonStyle(.plain).help(SceneText.zoomReset)
      .accessibilityLabel(Text(SceneText.zoomReset))
      .accessibilityValue(Text("\(Int((lens.zoom * 100).rounded())) percent"))
      iconButton("plus", SceneText.zoomIn) { lens.zoom = clampZoom(lens.zoom * 1.3) }
      Divider().frame(height: 16)
      let following = lens.follow && pose != nil
      Toggle(isOn: Binding(
        get: { lens.follow && pose != nil },
        set: { lens.setFollow($0, at: displayedCentre) }
      )) {
        Image(systemName: "scope").font(.system(size: 13, weight: .medium))
          .frame(width: 28, height: 24).contentShape(Rectangle())
          .foregroundStyle(following ? Color.accentColor : Color.primary)
          .overlay(alignment: .bottomTrailing) {
            if following {
              Image(systemName: "checkmark.circle.fill")
                .font(.system(size: 10, weight: .bold)).foregroundStyle(Color.accentColor)
                .background(.background, in: Circle())
            }
          }
      }
      .toggleStyle(.button).buttonStyle(.plain)
      .help(following ? SceneText.stopFollowing : SceneText.centre)
      .accessibilityLabel(Text(SceneText.centre))
      .accessibilityAddTraits(following ? .isSelected : [])
      .disabled(pose == nil)
    }
    .padding(4).glassEffect(.regular, in: Capsule())
  }

  private func iconButton(
    _ symbol: String, _ title: String, action: @escaping () -> Void
  ) -> some View {
    Button(action: action) {
      Image(systemName: symbol).font(.system(size: 13, weight: .medium))
        .frame(width: 28, height: 24).contentShape(Rectangle())
        .foregroundStyle(Color.primary)
    }
    .buttonStyle(.plain).help(title).accessibilityLabel(Text(title))
  }
}

// MARK: - HUD

/// The small panel at the top left of the scene.
struct HUD: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun

  private var phaseSymbol: String {
    if !run.running { return "stop.circle.fill" }
    return run.paused ? "pause.circle.fill" : "play.circle.fill"
  }

  var body: some View {
    VStack(alignment: .leading, spacing: 3) {
      Label(Strings.sceneStatus(ui.plan?.name, run.phase), systemImage: phaseSymbol)
        .font(.callout.weight(.semibold))
      if let p = run.livePose {
        Text(String(format: "X %.2f m   Y %.2f m   Yaw %.1f°", p.x, p.y, p.yaw * 180 / .pi))
          .font(.system(.callout, design: .monospaced)).monospacedDigit()
      } else {
        HStack(spacing: 4) {
          Text("X, Y, Yaw").font(.system(.callout, design: .monospaced))
          NoSignal().font(.callout)
        }
      }
      if let plan = ui.plan {
        Text(
          String(
            localized:
              "Reality (\(plan.name)) · \(plan.segments.count) zones · \(Int((plan.cell * 100).rounded())) cm cell"
          )
            + (plan.mesh != nil ? String(localized: " · mesh") : "")
        )
        .font(.caption).foregroundStyle(.secondary)
      }
    }
    .padding(10)
    .glassEffect(.regular, in: RoundedRectangle(cornerRadius: 14))
    .accessibilityElement(children: .combine)
  }
}

// MARK: - Robot map inset

/// The map the robot's own application builds, in its own frame, with the
/// state line under it. The button beside the title opens the comparison
/// with the house.
struct RobotMapInset: View {
  @ObservedObject var ui: RobotUI
  @ObservedObject var run: LinuxRun
  @State private var comparing = false

  var body: some View {
    VStack(alignment: .leading, spacing: 6) {
      HStack(spacing: 6) {
        Text(RobotMapText.robotMap).font(.callout.weight(.semibold))
        Text(RobotMapText.slam).font(.caption2.weight(.bold))
          .padding(.horizontal, 5).padding(.vertical, 1)
          .overlay(Capsule().strokeBorder(Color.secondary))
        Spacer(minLength: 8)
        Button {
          comparing = true
        } label: {
          Image(systemName: "rectangle.split.3x1")
            .frame(width: 20, height: 20).contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .help(RobotMapText.compare)
        .accessibilityLabel(Text(RobotMapText.compare))
        Button {
          ui.mapInsetExpanded.toggle()
        } label: {
          Image(systemName: ui.mapInsetExpanded ? "chevron.down" : "chevron.up")
            .frame(width: 20, height: 20).contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .help(ui.mapInsetExpanded ? SceneText.collapse : SceneText.expand)
        .accessibilityLabel(Text(ui.mapInsetExpanded ? SceneText.collapse : SceneText.expand))
      }
      if ui.mapInsetExpanded {
        let map = run.robotMap
        if let state = RobotMapText.state(map, running: run.running) {
          HStack(spacing: 6) {
            Image(systemName: "map")
            Text(state).fixedSize(horizontal: false, vertical: true)
          }
          .font(.callout).foregroundStyle(.secondary)
          .frame(maxWidth: .infinity, minHeight: 64)
        } else {
          RobotMapPicture(map: map)
            .frame(height: 150)
            .accessibilityElement()
            .accessibilityLabel(Text(RobotMapText.description(map, running: run.running)))
            .accessibilityAddTraits(.isImage)
          Text(RobotMapText.line(map, running: run.running))
            .font(.caption).foregroundStyle(.secondary).monospacedDigit()
            .lineLimit(2).fixedSize(horizontal: false, vertical: true)
        }
      }
    }
    .padding(10).frame(width: 250)
    .glassEffect(.regular, in: RoundedRectangle(cornerRadius: 14))
    .help(SceneText.mapTip)
    .sheet(isPresented: $comparing) {
      RobotMapComparison(run: run, plan: ui.plan).id(ui.plan?.comparison.id)
    }
  }
}

/// The dock label follows the camera actually presented by the scene. The
/// map is part of the scene and needs no screen-space shift.
private struct FollowShift<Content: View>: View {
  let source: PoseSource
  let camera: MapCamera
  /// The pose the camera was made with.
  let sample: [Double]
  @ViewBuilder let content: (MapCamera) -> Content
  @State private var running = false

  var body: some View {
    let revision = source.revision
    TimelineView(.animation(paused: !running)) { _ in
      content(shifted)
    }
    .task(id: revision) {
      guard camera.follows else {
        running = false
        return
      }
      running = true
      while source.moving() {
        do { try await Task.sleep(for: .milliseconds(100)) } catch { return }
      }
      running = false
    }
  }

  private var shifted: MapCamera {
    // The state the scene's last frame was drawn from, not a read of its own.
    let layout = FrameLayout(
      shown: source.presented, sample: SIMD2(sample[0], sample[1]), follows: camera.follows)
    return camera.shifted(dx: layout.cameraShift.x, dy: layout.cameraShift.y)
  }
}
