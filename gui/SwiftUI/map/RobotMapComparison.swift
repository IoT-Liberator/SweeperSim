// SPDX-License-Identifier: Apache-2.0
import SwiftUI

// The three maps side by side: the scene with the true path, the robot's own map,
// and that map laid over the scene.

/// The comparison the inset opens: the scene with the true path, the robot's
/// own map with its believed path, and the robot's map laid over the scene,
/// all at one scale. A view of values, so that it can be drawn off screen.
struct RobotMapComparisonPanes: View {
  let map: RobotMapModel
  let sceneFile: SceneFile
  let scan: ReferenceScan?
  /// The true path and pose, scene metres.
  let trail: [CGPoint]
  let truePose: SIMD3<Double>?
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let palette = RobotMapPalette(scheme)
    let pictures = RobotMapPictures.shared
    let picture = pictures.scenePicture(sceneFile, scan: scan, palette: palette)
    let receded = pictures.scenePicture(sceneFile, scan: scan, palette: palette, muted: true)
    let own = pictures.map(map, style: .own, palette: palette)
    let laid = pictures.map(map, style: .wallsAndFree, palette: palette)
    let metres = SIMD2(Double(sceneFile.width), Double(sceneFile.height)) * sceneFile.cell
    let truePath = trail.map { SIMD2(Double($0.x), Double($0.y)) }
    HStack(alignment: .top, spacing: 12) {
      pane(L.mapPaneTrue) { context, size in
        let scene = sceneTransform(metres, size)
        if let picture { RobotMapDrawing.cells(picture, cellTransform.concatenating(scene), in: context) }
        RobotMapDrawing.line(truePath, scene, color: palette.trailColor, width: 2, in: context)
        if let truePose {
          RobotMapDrawing.marker(
            at: SIMD2(truePose.x, truePose.y), yaw: truePose.z, reach: 0.1, scene,
            color: palette.trailColor, size: 6, in: context)
        }
      }
      pane(L.mapPaneBelieved) { context, size in
        context.fill(Path(CGRect(origin: .zero, size: size)), with: .color(palette.color(palette.theme.void)))
        guard let box = RobotMapDrawing.bounds(map) else { return }
        // The scale of the scene panes, so that the three compare.
        let scale = min(size.width / metres.x, size.height / metres.y) / 1000
        RobotMapDrawing.own(
          map, image: own, RobotMapDrawing.middle(box, in: size, scale: scale, fit: map.fit), palette: palette,
          in: context)
      }
      .overlay {
        if let state = map.words(running: true).state, map.grid == nil {
          Text(state).font(.callout).foregroundStyle(.secondary).multilineTextAlignment(.center)
            .padding()
        }
      }
      pane(L.mapPaneOver) { context, size in
        let scene = sceneTransform(metres, size)
        if let receded { RobotMapDrawing.cells(receded, cellTransform.concatenating(scene), in: context) }
        guard let fit = map.fit else { return }
        RobotMapDrawing.laid(
          map, image: laid, fit: fit, scene: scene, truePath: truePath, palette: palette, in: context)
      }
      .overlay {
        if map.fit == nil {
          Text(map.words(running: true).alignment).font(.callout).foregroundStyle(.secondary)
            .multilineTextAlignment(.center).padding(8)
            .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 8))
        }
      }
    }
  }

  /// A cell of the scene in scene metres.
  private var cellTransform: CGAffineTransform {
    let cell = scan?.cell ?? sceneFile.cell
    return CGAffineTransform(scaleX: cell, y: cell)
  }

  /// Scene metres to points: the whole scene centred, y up.
  private func sceneTransform(_ metres: SIMD2<Double>, _ size: CGSize) -> CGAffineTransform {
    RobotMapDrawing.fitting(
      CGRect(x: 0, y: 0, width: metres.x, height: metres.y), in: size)
  }

  private func pane(
    _ title: String, draw: @escaping (GraphicsContext, CGSize) -> Void
  ) -> some View {
    VStack(alignment: .leading, spacing: 6) {
      Text(title).font(.headline)
      Canvas { context, size in draw(context, size) }
        .aspectRatio(CGFloat(sceneFile.width) / CGFloat(sceneFile.height), contentMode: .fit)
        .background(RobotMapPalette(scheme).color(
          scan == nil ? RobotMapPalette(scheme).theme.background : RobotMapPalette(scheme).theme.void))
        .clipShape(RoundedRectangle(cornerRadius: 8))
        .accessibilityElement()
        .accessibilityLabel(Text(title))
        .accessibilityAddTraits(.isImage)
    }
    .frame(maxWidth: .infinity)
  }
}

/// The legend under the comparison: each mark with its words.
struct RobotMapLegend: View {
  var rooms = false
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let palette = RobotMapPalette(scheme)
    HStack(spacing: 18) {
      entry(L.mapTruePath) {
        Capsule().fill(palette.trailColor).frame(width: 22, height: 3)
      }
      entry(L.mapBelievedPath) {
        Capsule().fill(palette.believedColor).frame(width: 22, height: 1.5)
      }
      entry(L.mapWalls) {
        Rectangle().fill(palette.believedColor).frame(width: 8, height: 8)
      }
      entry(L.mapFreeSpace) {
        Rectangle().fill(palette.believedColor.opacity(0.22)).frame(width: 14, height: 10)
      }
      if rooms {
        entry(L.mapRooms) {
          HStack(spacing: 1) {
            ForEach(1...3, id: \.self) { room in
              Rectangle().fill(palette.color(RobotRoomTint.colour(room, dark: palette.dark))).frame(width: 6, height: 10)
            }
          }
          .overlay(Rectangle().strokeBorder(Color.secondary, lineWidth: 0.5))
        }
      }
    }
    .font(.callout)
  }

  private func entry<Mark: View>(_ title: String, @ViewBuilder mark: () -> Mark) -> some View {
    HStack(spacing: 6) {
      mark().frame(width: 24)
      Text(title)
    }
    .accessibilityElement(children: .combine)
  }
}

/// The sheet the inset opens: the three panes, live.
struct RobotMapComparison: View {
  let run: RobotRun
  let sceneFile: SceneFile?
  @State private var scan: ReferenceScan?
  @State private var failed = false
  @Environment(\.dismiss) private var dismiss

  var body: some View {
    VStack(alignment: .leading, spacing: 12) {
      HStack(alignment: .firstTextBaseline) {
        Text(L.mapCompareTitle).font(.title2.weight(.semibold))
        Text(L.mapSlam).font(.caption2.weight(.bold))
          .padding(.horizontal, 5).padding(.vertical, 1)
          .overlay(Capsule().strokeBorder(Color.secondary))
        Spacer()
        Text(run.robotMap.words(running: run.running).line)
          .font(.callout).foregroundStyle(.secondary).monospacedDigit()
      }
      if let sceneFile {
        if sceneFile.mesh == nil || scan != nil {
          RobotMapComparisonPanes(
            map: run.robotMap, sceneFile: sceneFile, scan: scan, trail: run.poseTrail,
            truePose: run.livePose.map { SIMD3($0.x, $0.y, $0.yaw) })
        } else if failed {
          ContentUnavailableView(L.mapIdealFailed, systemImage: "house.slash")
        } else {
          ProgressView(L.mapComputing).frame(maxWidth: .infinity, maxHeight: .infinity)
            .task {
              let height = (try? run.geometry.get())?.lidar?.position[2]
              do { scan = try await sceneFile.comparison.load(sceneFile: sceneFile, scannerHeight: height) }
              catch { failed = true }
            }
        }
      } else {
        ContentUnavailableView(L.statusNoScene, systemImage: "house.slash")
      }
      HStack {
        RobotMapLegend(rooms: run.robotMap.rooms != nil)
        Spacer()
        Text(run.robotMap.words(running: run.running).alignment).font(.callout).foregroundStyle(.secondary)
          .monospacedDigit()
      }
      HStack {
        if let sceneFile, sceneFile.mesh == nil || scan != nil {
          VStack(alignment: .leading, spacing: 3) {
            if let orientation = run.robotMap.words(running: run.running).orientation {
              Text(orientation).monospacedDigit()
            }
            if scan != nil { Text(L.mapIdealLegend) }
          }
          .font(.callout).foregroundStyle(.secondary)
        }
        Spacer()
        Button(L.btnDone) { dismiss() }.keyboardShortcut(.defaultAction)
      }
    }
    .padding(20)
    .frame(minWidth: 1040, idealWidth: 1240, minHeight: 500)
  }
}
