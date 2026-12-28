// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The Simulation screen: the scene with its overlays above, the resizable
/// dock below. The right column is the window's inspector.
struct SimulationScreen: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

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
    .accessibilityLabel(Text(L.panelResize))
    .accessibilityValue(Text(L.panelPoints(n: Int(ui.dockHeight))))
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

// Each part is a view of its own, so that a change of the run builds only the
// part that shows it.

struct ScenePane: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject var lens: SceneCamera
  /// Where the robot, the follow camera and the scanner's beam are drawn from.
  @State private var source = PoseSource()

  var body: some View {
    ZStack {
      SceneContent(ui: ui, run: run, lens: lens, source: source)
        .ignoresSafeArea(.container, edges: .top)
      SceneOverlays(ui: ui, run: run, lens: lens, source: source)
    }
    .background(Theme.window)
    .onChange(of: ui.sceneFile?.source) {
      // A point frozen in one scene has no meaning in another.
      if lens.fixedCentre != nil { lens.showWholeScene() }
    }
  }
}

private func clampZoom(_ z: Double) -> Double { min(6, max(0.65, z)) }

/// Freeze the view where the render loop last put it. The POSE sample alone can
/// be several frames behind the robot on screen.
@MainActor private func displayedCentre(_ run: RobotRun, _ source: PoseSource) -> SIMD2<Double>? {
  guard let p = run.livePose else { return nil }
  return source.presented.map { SIMD2($0.x, $0.y) } ?? SIMD2(p.x, p.y)
}

/// The scene, the labels that lie on it and the gestures that move it. It is
/// built for every sample of the robot and its scanner.
private struct SceneContent: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject var lens: SceneCamera
  let source: PoseSource
  @GestureState private var drag = CGSize.zero
  @GestureState private var pinch: CGFloat = 1

  private var pose: [Double]? {
    if let p = run.livePose { return [p.x, p.y, p.yaw] }
    return nil
  }

  var body: some View {
    if let sceneFile = ui.sceneFile {
      GeometryReader { proxy in
        let _ = source.attach(run.snapshots)
        let _ = source.push(pose, scene: "\(sceneFile.source) \(run.robot.value)")
        let at = pose ?? sceneFile.start
        let camera = camera(sceneFile, proxy.size)
        let history = ScanHistory()
        let _ = history.setTrail(run.poseTrail)
        let _ = history.setBeams(run.scanBeams)
        ZStack {
          SceneViewport(
            sceneFile: sceneFile, camera: camera, pose: at, history: history,
            emitted: history.last?.tick ?? 0,
            showRays: ui.showLidar, showHits: ui.showLidar, showTrail: ui.showTrail,
            active: ui.screen == .simulation, source: source,
            softReader: run.snapshots, geometry: try? ui.geometry.get(), robot: run.robot.description,
            changedParts: run.changedParts,
            meshFault: { [value = run.robot.value] in run.drew(value, meshFault: $0) },
            robotMap: ui.showRobotMap && run.tellsMap ? .init(model: run.robotMap, revision: run.robotMapRevision) : nil,
            cloud: ui.showCloud ? run.cloud : nil,
            brushes: run.brushes, showMainBrush: ui.showMainBrush, showSideBrush: ui.showSideBrush
          )
          .id("\(run.robot.value) \(run.robotReadings)")
          .frame(width: proxy.size.width, height: proxy.size.height)
          .allowsHitTesting(false)
          Color.clear.contentShape(Rectangle())
            .gesture(
              DragGesture(minimumDistance: 3)
                .updating($drag) { value, state, _ in state = value.translation }
                .onChanged { _ in
                  if lens.follow { lens.setFollow(false, at: displayedCentre(run, source)) }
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
      // Above the effect, not under it: the copy the effect makes of its content
      // did not paint a label again after the view changed, until something else
      // changed it.
      .overlay {
        GeometryReader { proxy in labels(sceneFile, camera(sceneFile, proxy.size)) }
          .clipped().allowsHitTesting(false)
      }
      .overlay(alignment: .bottom) {
        if let why = sceneFile.meshViewProblem {
          Label("\(L.errorMeshUnavailable) \(why)", systemImage: "exclamationmark.triangle")
            .font(.callout).textSelection(.enabled).padding(10)
            .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 8))
            .padding(16)
        }
      }
    } else if let problem = ui.planProblem {
      ContentUnavailableView {
        Label(L.statusNoScene, systemImage: "house.slash")
      } description: {
        Text(problem)
      } actions: {
        Button(L.menuOpenScene) { ui.scenes.chooseFile() }
          .disabled(!ui.canChangeScene)
        Button(L.sceneChooseRobot) { ui.showSettings = true }
      }
    } else {
      ProgressView(L.sceneLoading).frame(maxWidth: .infinity, maxHeight: .infinity)
    }
  }

  private func camera(_ sceneFile: SceneFile, _ size: CGSize) -> SceneProjection {
    SceneProjection(
      sceneFile: sceneFile, size: size, pose: pose ?? sceneFile.start, quarter: lens.quarter,
      overhead: lens.overhead, zoom: clampZoom(lens.zoom * pinch),
      pan: CGSize(width: lens.pan.width + drag.width, height: lens.pan.height + drag.height),
      follow: lens.follow && pose != nil, fixedCentre: lens.fixedCentre)
  }

  /// The dock's name and the robot's room numbers, where the scene has them.
  private func labels(_ sceneFile: SceneFile, _ camera: SceneProjection) -> some View {
    let at = pose ?? sceneFile.start
    return ZStack {
      if let dock = sceneFile.dock {
        FollowShift(source: source, camera: camera, sample: at) { shifted in
          Label(L.sceneDock, systemImage: "bolt.fill")
            .font(.caption.weight(.semibold)).padding(.horizontal, 6).padding(.vertical, 3)
            .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 6))
            .position(shifted.project(dock[0], dock[1], 0.1))
        }
      }
      if ui.showRobotMap, let rooms = run.robotMap.rooms, let fit = run.robotMap.fit {
        FollowShift(source: source, camera: camera, sample: at) { shifted in
          ForEach(rooms.labels, id: \.id) { label in
            let at = fit.scene(rooms.centreMM(label))
            Text("\(label.id)").font(.caption.weight(.bold).monospacedDigit())
              .padding(.horizontal, 6).padding(.vertical, 3)
              .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 6))
              .position(shifted.project(at.x, at.y, 0.1))
              .accessibilityLabel(Text("\(L.mapRooms) \(label.id)"))
          }
        }
      }
    }
  }

  private var sceneDescription: String {
    let view = lens.overhead ? L.viewTop : L.viewIso
    let where_: String
    if let p = run.livePose {
      where_ = L.scenePose(x: Units.metres(p.x), y: Units.metres(p.y), deg: Units.degrees(p.yaw))
    } else {
      where_ = L.sensorValueNoSignal
    }
    return L.sceneName(view: view, pose: where_)
  }
}

/// What floats over the scene: the layers, the notes, the camera's controls and
/// the robot's own map.
private struct SceneOverlays: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject var lens: SceneCamera
  let source: PoseSource

  var body: some View {
    VStack(spacing: 0) {
      HStack(alignment: .top, spacing: 12) {
        VStack(alignment: .leading, spacing: 8) {
          LayerChips(ui: ui, run: run)
          if run.isBench {
            Label(L.mcuStandingStill, systemImage: "cpu")
              .font(.caption).foregroundStyle(.secondary)
              .fixedSize(horizontal: false, vertical: true)
              .padding(.horizontal, 8).padding(.vertical, 4)
              .glassEffect(.regular, in: RoundedRectangle(cornerRadius: 10))
          }
          if ui.showMainBrush || ui.showSideBrush { brushLegend }
          if ui.showRobotMap && run.tellsMap && run.robotMap.fit == nil {
            Label(RobotMapText.alignment(run.robotMap), systemImage: "map")
              .font(.caption).foregroundStyle(.secondary)
              .padding(.horizontal, 8).padding(.vertical, 4)
              .glassEffect(.regular, in: Capsule())
          }
        }
        Spacer(minLength: 0)
        VStack(alignment: .trailing, spacing: 8) {
          viewPicker
          ZoomControls(run: run, lens: lens, source: source)
        }
      }
      Spacer(minLength: 0)
      HStack(alignment: .bottom) {
        if run.tellsMap { RobotMapInset(ui: ui, run: run) }
        Spacer(minLength: 0)
      }
    }
    .padding(12)
  }

  private var brushLegend: some View {
    VStack(alignment: .leading, spacing: 3) {
      Text(L.brushEstimates).fontWeight(.semibold)
      if ui.showMainBrush {
        Label { Text(L.layerMainBrush) } icon: {
          Image(systemName: "rectangle.fill").foregroundStyle(Theme.ok)
        }
      }
      if ui.showSideBrush { Label(L.brushArcs, systemImage: "scribble") }
    }
    .font(.caption).fixedSize(horizontal: false, vertical: true)
    .padding(.horizontal, 8).padding(.vertical, 5)
    .glassEffect(.regular, in: RoundedRectangle(cornerRadius: 10))
    .accessibilityElement(children: .combine)
    .help(L.brushEstimated)
  }

  private var viewPicker: some View {
    Picker(L.viewLabel, selection: $lens.overhead) {
      Text(L.viewTop).tag(true)
      Text(L.viewIso).tag(false)
    }
    .pickerStyle(.segmented).labelsHidden().frame(width: 190)
    .padding(4).glassEffect(.regular, in: Capsule())
    .onChange(of: lens.overhead) { lens.pan = .zero }
  }
}

private struct LayerChips: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  var body: some View {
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
        Menu(L.layerGroup) {
          trackLayers
          otherLayers
          mapLayer
        }
        .menuStyle(.borderlessButton).fixedSize()
        .padding(.horizontal, 10).frame(minHeight: 32).glassEffect(.regular, in: Capsule())
      }
    }
    .accessibilityElement(children: .contain)
    .accessibilityLabel(Text(L.layerGroup))
  }

  @ViewBuilder private var trackLayers: some View {
    let main = ui.brushControls?.main == true
    let side = ui.brushControls?.side == true
    let mainTip = main ? "\(L.brushBand)\n\(L.brushEstimated)" : L.brushNoMain
    let sideTip = side ? "\(L.brushArcHelp)\n\(L.brushEstimated)" : L.brushNoSide
    Toggle(L.layerTrail, isOn: $ui.showTrail)
    Toggle(L.layerMainBrush, isOn: $ui.showMainBrush)
      .disabled(!main).help(mainTip).accessibilityHint(Text(mainTip))
    Toggle(L.layerSideBrush, isOn: $ui.showSideBrush)
      .disabled(!side).help(sideTip).accessibilityHint(Text(sideTip))
  }

  @ViewBuilder private var otherLayers: some View {
    Toggle(L.layerLidar, isOn: $ui.showLidar)
    Toggle(L.layerCloud, isOn: $ui.showCloud)
      .help(L.layerCloudHelp).accessibilityHint(Text(L.layerCloudHelp))
  }

  @ViewBuilder private var mapLayer: some View {
    if run.tellsMap { mapToggle }
  }

  private var mapToggle: some View {
    Toggle(L.mapTitle, isOn: $ui.showRobotMap)
      .disabled(run.isBench)
      .help(run.isBench ? L.statusNotSimulated : "\(L.mapOverlayHelp)\n\(RobotMapText.alignment(run.robotMap))")
  }

  @ViewBuilder private var otherLayerChips: some View {
    otherLayers
    mapLayer.toggleStyle(ChipToggleStyle(tint: Theme.linuxDomain))
  }
}

private struct ZoomControls: View {
  let run: RobotRun
  @ObservedObject var lens: SceneCamera
  let source: PoseSource

  var body: some View {
    HStack(spacing: 2) {
      if !lens.overhead {
        iconButton("rotate.left", L.viewRotateLeft) {
          lens.quarter = (lens.quarter + 3) % 4
          lens.pan = .zero
        }
        iconButton("rotate.right", L.viewRotateRight) {
          lens.quarter = (lens.quarter + 1) % 4
          lens.pan = .zero
        }
        Divider().frame(height: 16)
      }
      iconButton("minus", L.viewZoomOut) { lens.zoom = clampZoom(lens.zoom / 1.3) }
      Button(action: lens.showWholeScene) {
        Text(L.viewZoomValue(percent: Int((lens.zoom * 100).rounded()))).font(.callout.monospacedDigit())
          .frame(minWidth: 44, minHeight: 24)
      }
      .buttonStyle(.plain).help(L.viewFit)
      .accessibilityLabel(Text(L.viewFit))
      .accessibilityValue(Text(L.viewZoomSpoken(percent: Int((lens.zoom * 100).rounded()))))
      iconButton("plus", L.viewZoomIn) { lens.zoom = clampZoom(lens.zoom * 1.3) }
      Divider().frame(height: 16)
      let following = lens.follow && run.hasPose
      Toggle(isOn: Binding(
        get: { lens.follow && run.hasPose },
        set: { lens.setFollow($0, at: displayedCentre(run, source)) }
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
      .help(following ? L.viewUnfollow : L.viewFollow)
      .accessibilityLabel(Text(L.viewFollow))
      .accessibilityAddTraits(following ? .isSelected : [])
      .disabled(!run.hasPose)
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

// MARK: - Robot map inset

/// The map the robot's own application builds, in its own frame, with the
/// state line under it. The button beside the title opens the comparison
/// with the scene.
struct RobotMapInset: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @State private var comparing = false

  var body: some View {
    VStack(alignment: .leading, spacing: 6) {
      HStack(spacing: 6) {
        Text(L.mapTitle).font(.callout.weight(.semibold))
        Text(L.mapSlam).font(.caption2.weight(.bold))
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
        .help(L.mapCompare)
        .accessibilityLabel(Text(L.mapCompare))
        .disabled(run.isBench)
        Button {
          ui.mapInsetExpanded.toggle()
        } label: {
          Image(systemName: ui.mapInsetExpanded ? "chevron.down" : "chevron.up")
            .frame(width: 20, height: 20).contentShape(Rectangle())
        }
        .buttonStyle(.plain)
        .help(ui.mapInsetExpanded ? L.mapHide : L.mapShow)
        .accessibilityLabel(Text(ui.mapInsetExpanded ? L.mapHide : L.mapShow))
      }
      if ui.mapInsetExpanded {
        let map = run.robotMap
        if let state = run.isBench ? L.statusNotSimulated : RobotMapText.state(map, running: run.running) {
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
    .help(L.mapHelp)
    .sheet(isPresented: $comparing) {
      RobotMapComparison(run: run, sceneFile: ui.sceneFile).id(ui.sceneFile?.comparison.id)
    }
  }
}

/// The dock label follows the camera actually presented by the scene. The
/// map is part of the scene and needs no screen-space shift.
private struct FollowShift<Content: View>: View {
  let source: PoseSource
  let camera: SceneProjection
  /// The pose the camera was made with.
  let sample: [Double]
  @ViewBuilder let content: (SceneProjection) -> Content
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

  private var shifted: SceneProjection {
    // The state the scene's last frame was drawn from, not a read of its own.
    let layout = FrameLayout(
      shown: source.presented, sample: SIMD2(sample[0], sample[1]), follows: camera.follows)
    return camera.shifted(dx: layout.cameraShift.x, dy: layout.cameraShift.y)
  }
}
