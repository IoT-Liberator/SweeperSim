// SPDX-License-Identifier: Apache-2.0
import SwiftUI

// The robot's map by itself, the map window and the LiDAR scope.

/// The robot's map in its own frame with its figures under it, in place of the
/// scene or in the map window.
struct RobotMapAlone: View {
  let run: RobotRun
  /// Kept free above the picture for what floats there.
  var top = 0.0
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let map = run.robotMap
    let palette = RobotMapPalette(scheme)
    VStack(spacing: 8) {
      if let state = run.isBench ? L.statusNotSimulated : RobotMapText.state(map, running: run.running) {
        ContentUnavailableView(state, systemImage: "map")
      } else {
        RobotMapPicture(map: map)
          .accessibilityElement()
          .accessibilityLabel(Text(RobotMapText.description(map, running: run.running)))
          .accessibilityAddTraits(.isImage)
        Text(RobotMapText.summary(map)).font(.callout).monospacedDigit().foregroundStyle(.secondary)
      }
    }
    .padding(12).padding(.top, top)
    .frame(maxWidth: .infinity, maxHeight: .infinity)
    .background(palette.color(palette.theme.void))
  }
}

/// The robot's map over the floor plan, flat and from above: the registered
/// map, or with `scan` the same over the ideal scan.
private struct RobotMapOverPlan: View {
  let run: RobotRun
  let sceneFile: SceneFile
  let scan: ReferenceScan?
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let palette = RobotMapPalette(scheme)
    let map = run.robotMap
    let pictures = RobotMapPictures.shared
    let plan = pictures.scenePicture(sceneFile, scan: scan, palette: palette, muted: scan == nil)
    let laid = pictures.map(map, style: .wallsAndFree, palette: palette)
    let trail = run.poseTrail.map { SIMD2(Double($0.x), Double($0.y)) }
    VStack(spacing: 8) {
      Canvas { context, size in
        // The ideal scan has its own cells; a scene without a mesh draws its grid.
        let cell = scan?.cell ?? sceneFile.cell
        let metres = CGRect(
          x: 0, y: 0, width: Double(scan?.width ?? sceneFile.width) * cell,
          height: Double(scan?.height ?? sceneFile.height) * cell)
        let onto = RobotMapDrawing.fitting(metres, in: size)
        if let plan {
          RobotMapDrawing.cells(plan, CGAffineTransform(scaleX: cell, y: cell).concatenating(onto), in: context)
        }
        if let fit = map.fit {
          RobotMapDrawing.laid(
            map, image: laid, fit: fit, scene: onto, truePath: trail, palette: palette, in: context)
        }
      }
      .accessibilityElement()
      .accessibilityLabel(Text(RobotMapText.description(map, running: run.running)))
      .accessibilityAddTraits(.isImage)
      Text(RobotMapText.summary(map)).font(.callout).monospacedDigit().foregroundStyle(.secondary)
    }
    .padding(12)
  }
}

/// The window of the robot's map: alone, registered or over the ideal scan.
struct MapWindow: View {
  @ObservedObject var ui: RobotUI
  @State private var mode = MapMode.alone
  @State private var scan: (id: UUID, scan: ReferenceScan)?
  @State private var failed = false

  var body: some View {
    let run = ui.run
    Group {
      if !run.tellsMap || run.isBench {
        ContentUnavailableView(L.statusNotSimulated, systemImage: "map")
      } else if mode == .alone {
        RobotMapAlone(run: run)
      } else if let sceneFile = ui.sceneFile {
        if mode == .reference && sceneFile.mesh != nil && scan?.id != sceneFile.comparison.id {
          if failed {
            ContentUnavailableView(L.mapIdealFailed, systemImage: "house.slash")
          } else {
            ProgressView(L.mapComputing)
              .task(id: sceneFile.comparison.id) { await load(sceneFile) }
          }
        } else {
          RobotMapOverPlan(run: run, sceneFile: sceneFile, scan: mode == .reference ? scan?.scan : nil)
        }
      } else {
        ContentUnavailableView(L.statusNoScene, systemImage: "house.slash")
      }
    }
    .frame(minWidth: 520, maxWidth: .infinity, minHeight: 400, maxHeight: .infinity)
    .toolbar {
      ToolbarItem(placement: .principal) {
        Picker(L.mapFloor, selection: $mode) {
          ForEach(MapMode.allCases.filter { $0 != .scene }) { Text($0.title).tag($0) }
        }
        .pickerStyle(.segmented).labelsHidden().fixedSize()
        .accessibilityLabel(Text(L.mapFloor))
      }
    }
    .onChange(of: ui.sceneFile?.source) { failed = false }
  }

  private func load(_ sceneFile: SceneFile) async {
    do {
      let height = (try? ui.run.geometry.get())?.lidar?.position[2]
      scan = (sceneFile.comparison.id, try await sceneFile.comparison.load(sceneFile: sceneFile, scannerHeight: height))
    } catch { failed = true }
  }
}

/// The window of the scanner's current rays around the robot, which faces up.
struct ScopeWindow: View {
  @ObservedObject var ui: RobotUI
  @State private var range = SharedData.scopeRange

  var body: some View {
    ScopePicture(run: ui.run, range: range)
      .frame(minWidth: 420, maxWidth: .infinity, minHeight: 400, maxHeight: .infinity)
      .toolbar {
        ToolbarItem(placement: .principal) {
          Picker(L.mapScope, selection: $range) {
            ForEach(SharedData.scopeRanges, id: \.self) { Text(String(format: "%g m", $0)).tag($0) }
          }
          .pickerStyle(.segmented).labelsHidden().fixedSize()
          .accessibilityLabel(Text(L.mapScope))
        }
      }
  }
}

struct ScopePicture: View {
  let run: RobotRun
  let range: Double
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let theme = scheme == .dark ? SceneTheme.night : .day
    let beams = run.scanBeams
    let now = UInt64(max(0, run.virtualSeconds ?? 0) * 72e6)
    let yaw = run.livePose?.yaw ?? 0
    // Only an emulated board and the MCU alone tell a scanner state of their own.
    let told: Double? = if case .turning(let rpm) = run.scanner { rpm } else { nil }
    let rpm = told ?? run.newestRow?.rpm ?? run.bench?.scannerRPM ?? 0
    let count = LidarScope.rays(beams, now: now, yaw: yaw, range: range, radius: 1).count
    let status = L.mapScopeStatus(rpm: Units.rpm(rpm), rays: L.telemetryRays(n: count))
    VStack(spacing: 8) {
      Canvas { context, size in
        let radius = max(1, min(size.width, size.height) / 2 - 8)
        let centre = CGPoint(x: size.width / 2, y: size.height / 2)
        let grid = GraphicsContext.Shading.color(Color(nsColor: paint(theme.grid, 0.35)))
        for ring in 1...4 {
          let r = radius * Double(ring) / 4
          context.stroke(
            Path(ellipseIn: CGRect(x: centre.x - r, y: centre.y - r, width: 2 * r, height: 2 * r)), with: grid)
        }
        for spoke in 0..<12 {
          let a = Double(spoke) * .pi / 6
          var line = Path()
          line.move(to: centre)
          line.addLine(to: CGPoint(x: centre.x + radius * cos(a), y: centre.y + radius * sin(a)))
          context.stroke(line, with: grid)
        }
        for ray in LidarScope.rays(beams, now: now, yaw: yaw, range: range, radius: radius) {
          let end = CGPoint(x: centre.x + ray.end.x, y: centre.y + ray.end.y)
          var line = Path()
          line.move(to: centre)
          line.addLine(to: end)
          context.stroke(line, with: .color(Color(nsColor: paint(theme.rayNear, 0.55))), lineWidth: 0.8)
          if ray.echo {
            context.fill(
              Path(ellipseIn: CGRect(x: end.x - 2, y: end.y - 2, width: 4, height: 4)),
              with: .color(Color(nsColor: paint(theme.hit))))
          }
        }
        for ring in 1...4 {
          context.draw(
            Text(String(format: "%.2f m", range * Double(ring) / 4)).font(.caption2.monospacedDigit())
              .foregroundStyle(.secondary),
            at: CGPoint(x: centre.x + 4, y: centre.y - radius * Double(ring) / 4 + 2), anchor: .topLeading)
        }
        context.fill(
          Path(ellipseIn: CGRect(x: centre.x - 5, y: centre.y - 5, width: 10, height: 10)),
          with: .color(Color(nsColor: paint(theme.trail))))
      }
      .accessibilityElement()
      .accessibilityLabel(Text("\(L.mapScope): \(status)"))
      .accessibilityAddTraits(.isImage)
      Text(status).font(.callout).monospacedDigit().foregroundStyle(.secondary)
    }
    .padding(12)
    .background(Color(nsColor: paint(theme.background)))
  }
}
