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
  /// The ideal scan of one scene as a scene, or that it cannot be made.
  @State private var reference: (id: UUID, file: SceneFile?)?

  var body: some View {
    let mode = ui.mapMode(in: run)
    // A scene without a mesh is its own reference.
    let wanted = mode == .reference ? ui.sceneFile.flatMap { $0.mesh == nil ? nil : $0 } : nil
    let made = wanted.flatMap { file in reference?.id == file.comparison.id ? reference : nil }
    ZStack {
      SceneContent(
        ui: ui, run: run, bump: run.robotLive.bump, lens: lens, source: source, mode: mode,
        sceneFile: made?.file ?? ui.sceneFile
      )
      .ignoresSafeArea(.container, edges: .top)
      .accessibilityHidden(mode == .alone)
      if mode == .alone {
        RobotMapAlone(run: run, top: 48).ignoresSafeArea(.container, edges: .top)
      }
      SceneOverlays(
        ui: ui, run: run, lens: lens, source: source, mode: mode,
        referenceNote: wanted == nil ? nil : made == nil ? L.mapComputing : made?.file == nil ? L.mapIdealFailed : nil)
    }
    .background(Theme.window)
    .task(id: wanted?.comparison.id) {
      guard let wanted, reference?.id != wanted.comparison.id else { return }
      let height = (try? run.geometry.get())?.lidar?.position[2]
      let scan = try? await wanted.comparison.load(sceneFile: wanted, scannerHeight: height)
      reference = (wanted.comparison.id, scan.map(wanted.reference))
    }
    .onChange(of: ui.sceneFile?.source) {
      // A point frozen in one scene has no meaning in another.
      if lens.fixedCentre != nil { lens.showWholeScene() }
    }
  }
}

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
  @ObservedObject var bump: BumpMark
  @ObservedObject var lens: SceneCamera
  let source: PoseSource
  let mode: MapMode
  /// The scene that is drawn: the one in use, or its ideal scan.
  let sceneFile: SceneFile?
  @GestureState private var drag = CGSize.zero
  @GestureState private var pinch: CGFloat = 1
  @State private var stationDrawn = false

  private var pose: [Double]? {
    if let p = run.livePose { return [p.x, p.y, p.yaw] }
    return nil
  }

  var body: some View {
    if let sceneFile {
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
            active: ui.screen == .simulation && mode != .alone, source: source,
            softReader: run.snapshots, geometry: try? ui.geometry.get(), robot: run.robot.description,
            changedParts: run.changedParts,
            meshFault: { [value = run.robot.value] in run.drew(value, meshFault: $0) },
            stationShown: { stationDrawn = $0 },
            robotMap: mode.robotMapInFull || ui.showRobotMap && run.tellsMap
              ? .init(model: run.robotMap, revision: run.robotMapRevision, full: mode.robotMapInFull) : nil,
            bumped: ui.showContacts && bump.time != nil,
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
                .onEnded { lens.zoom(by: $0) }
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
        GeometryReader { proxy in
          let made = camera(sceneFile, proxy.size)
          FollowShift(source: source, camera: made, sample: pose ?? sceneFile.start) { shifted in
            SceneNames(
              ui: ui, run: run, bump: bump, sceneFile: sceneFile, camera: shifted, pose: pose ?? sceneFile.start,
              fullMap: mode.robotMapInFull, stationDrawn: stationDrawn)
          }
        }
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
      overhead: lens.overhead, zoom: SceneCamera.clamped(lens.zoom * pinch),
      pan: CGSize(width: lens.pan.width + drag.width, height: lens.pan.height + drag.height),
      follow: lens.follow && pose != nil, fixedCentre: lens.fixedCentre)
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
  let mode: MapMode
  /// Why the ideal scan is not drawn yet.
  let referenceNote: String?

  var body: some View {
    VStack(spacing: 0) {
      HStack(alignment: .top, spacing: 12) {
        VStack(alignment: .leading, spacing: 8) {
          if mode != .alone { LayerChips(ui: ui, run: run) }
          if run.isBench { note(L.mcuStandingStill, "cpu") }
          if mode != .alone {
            if ui.showMainBrush || ui.showSideBrush { brushLegend }
            if ui.showRobotMap && run.tellsMap || mode.robotMapInFull, run.robotMap.fit == nil {
              note(RobotMapText.alignment(run.robotMap), "map")
            }
            if mode == .reference { note(referenceNote ?? L.mapIdealLegend, "ruler") }
          }
        }
        Spacer(minLength: 0)
        VStack(alignment: .trailing, spacing: 8) {
          if mode != .alone {
            viewPicker
            ZoomControls(run: run, lens: lens, source: source)
          }
          mapMenu
        }
      }
      Spacer(minLength: 0)
      HStack(alignment: .bottom) {
        if run.tellsMap && mode == .scene { RobotMapInset(ui: ui, run: run) }
        Spacer(minLength: 0)
      }
    }
    .padding(12)
  }

  private func note(_ text: String, _ symbol: String) -> some View {
    Label(text, systemImage: symbol)
      .font(.caption).foregroundStyle(.secondary)
      .fixedSize(horizontal: false, vertical: true)
      .padding(.horizontal, 8).padding(.vertical, 4)
      .glassEffect(.regular, in: RoundedRectangle(cornerRadius: 10))
  }

  private var mapMenu: some View {
    Menu {
      MapMenuItems(ui: ui, run: run)
    } label: {
      Label(mode == .scene ? L.mapFloor : mode.title, systemImage: "map").font(.callout)
    }
    .menuStyle(.borderlessButton).fixedSize()
    .padding(.horizontal, 10).frame(minHeight: 32).glassEffect(.regular, in: Capsule())
    .help(L.mapFloor)
    .accessibilityLabel(Text(L.mapFloor))
    .accessibilityValue(Text(mode.title))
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
    let toggles = LayerToggles(ui: ui, run: run)
    let groups = SceneLayerKind.groups.indices
    GlassEffectContainer(spacing: 6) {
      ViewThatFits(in: .horizontal) {
        HStack(spacing: 6) {
          ForEach(groups, id: \.self) { toggles.group($0) }
        }
        .toggleStyle(ChipToggleStyle()).fixedSize()
        .padding(4).glassEffect(.regular, in: Capsule())
        VStack(alignment: .leading, spacing: 6) {
          ForEach(groups, id: \.self) { group in
            HStack(spacing: 6) { toggles.group(group) }
              .padding(4).glassEffect(.regular, in: Capsule())
          }
        }
        .toggleStyle(ChipToggleStyle()).fixedSize()
        Menu(L.layerGroup) { toggles }
          .menuStyle(.borderlessButton).fixedSize()
          .padding(.horizontal, 10).frame(minHeight: 32).glassEffect(.regular, in: Capsule())
      }
    }
    .accessibilityElement(children: .contain)
    .accessibilityLabel(Text(L.layerGroup))
  }
}

/// The scene's layers, as the chips over the scene and the menus offer them.
struct LayerToggles: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun

  var body: some View {
    ForEach(SceneLayerKind.groups.indices, id: \.self) { group($0) }
  }

  func group(_ index: Int) -> some View {
    ForEach(SceneLayerKind.groups[index], id: \.self) { toggle($0) }
  }

  @ViewBuilder private func toggle(_ layer: SceneLayerKind) -> some View {
    switch layer {
    case .trail: Toggle(L.layerTrail, isOn: $ui.showTrail)
    case .mainBrush:
      let has = ui.brushControls?.main == true
      brush(L.layerMainBrush, $ui.showMainBrush, has, has ? "\(L.brushBand)\n\(L.brushEstimated)" : L.brushNoMain)
    case .sideBrush:
      let has = ui.brushControls?.side == true
      brush(L.layerSideBrush, $ui.showSideBrush, has, has ? "\(L.brushArcHelp)\n\(L.brushEstimated)" : L.brushNoSide)
    // A robot without a scanner has nothing to show there.
    case .lidar:
      if run.hasLidar { Toggle(L.layerLidar, isOn: $ui.showLidar) }
    case .cloud:
      if run.hasLidar {
        Toggle(L.layerCloud, isOn: $ui.showCloud)
          .help(L.layerCloudHelp).accessibilityHint(Text(L.layerCloudHelp))
      }
    case .robotMap:
      if run.tellsMap {
        Toggle(L.mapTitle, isOn: $ui.showRobotMap)
          .toggleStyle(ChipToggleStyle(tint: Theme.linuxDomain))
          .disabled(run.isBench)
          .help(run.isBench ? L.statusNotSimulated : "\(L.mapOverlayHelp)\n\(RobotMapText.alignment(run.robotMap))")
      }
    case .contacts: Toggle(L.layerContacts, isOn: $ui.showContacts)
    case .zones:
      Toggle(L.layerZones, isOn: $ui.showZones)
        .disabled(ui.sceneFile?.segments.isEmpty != false)
    }
  }

  private func brush(_ title: String, _ on: Binding<Bool>, _ has: Bool, _ tip: String) -> some View {
    Toggle(title, isOn: on).disabled(!has).help(tip).accessibilityHint(Text(tip))
  }
}

/// The map modes and the two windows, for the menu over the scene and the View
/// menu.
struct MapMenuItems: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @Environment(\.openWindow) private var openWindow

  var body: some View {
    if run.tellsMap {
      Picker(L.mapFloor, selection: $ui.mapMode) {
        ForEach(MapMode.allCases) { Text($0.title).tag($0) }
      }
      .pickerStyle(.inline)
      .disabled(run.isBench)
      Divider()
      Button(L.mapWindow) { openWindow(id: MapWindowID.map) }
        .disabled(run.isBench)
    }
    Button(L.mapScope) { openWindow(id: MapWindowID.scope) }
  }
}

enum MapWindowID {
  static let map = "map", scope = "scope"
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
      iconButton("minus", L.viewZoomOut) { lens.zoom(by: 1 / 1.3) }
      Button(action: lens.showWholeScene) {
        Text(L.viewZoomValue(percent: Int((lens.zoom * 100).rounded()))).font(.callout.monospacedDigit())
          .frame(minWidth: 44, minHeight: 24)
      }
      .buttonStyle(.plain).help(L.viewFit)
      .accessibilityLabel(Text(L.viewFit))
      .accessibilityValue(Text(L.viewZoomSpoken(percent: Int((lens.zoom * 100).rounded()))))
      iconButton("plus", L.viewZoomIn) { lens.zoom(by: 1.3) }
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
