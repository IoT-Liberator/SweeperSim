// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
import SceneKit

extension SessionChecks {
  /// The scene's view draws whole frames, as when the app opens: from above
  /// and obliquely, over a grid and over a meshed scene, with every kind of
  /// ray, one of them mirrored by glass.
  @MainActor static func checkSceneFrames(runtime: URL) throws {
    let trace = TraceLibrary.load(runtime)
    let packaged = try SceneFile.read(from: URL(fileURLWithPath: "scenes/bathroom/bathroom.json"), runtime: runtime)
    precondition(packaged.hasDisplay)
    let grid = SceneFile(
      source: URL(fileURLWithPath: "synthetic"), name: "Synthetic", width: 40, height: 40, cell: 0.05,
      grid: String(repeating: ".", count: 1600), start: [1, 1, 0],
      drop: nil, wall: nil, stairs: nil, segments: [], dock: nil, dockApproach: nil,
      mesh: nil, viewFile: nil, meshView: nil, meshViewProblem: nil)
    let history = ScanHistory(api: trace)
    history.setBeams((0..<360).map { bin in
      let angle = Double(bin) * .pi / 180
      let x = 1 + 0.8 * cos(angle), y = 1 + 0.8 * sin(angle)
      return Beam(
        tick: UInt64(bin + 1), bin: bin, ox: 1, oy: 1, x: x, y: y, distance: 0.8,
        mirrored: bin == 100 ? [SIMD2(1, 1.5), SIMD2(0.6, 1.2)] : [])
    })
    history.setTrail([CGPoint(x: 0.5, y: 0.5), CGPoint(x: 1, y: 1)])
    precondition(history.beams.contains { !$0.mirrored.isEmpty })
    var frames = 0
    for first in [grid, packaged] {
      let renderer = MapRenderer(sceneFile: first, theme: .day, geometry: nil, robot: nil)
      defer { renderer.show(onScreen: false) }
      for scene in [first, first.hasDisplay ? grid : packaged] {
        for (theme, overhead) in [(SceneTheme.day, true), (.night, false), (.day, false)] {
          let camera = SceneProjection(
            sceneFile: scene, size: CGSize(width: 800, height: 600), pose: [1, 1, 0], quarter: 0, overhead: overhead,
            zoom: 1, pan: .zero, follow: false)
          let view = SceneViewport(
            sceneFile: scene, camera: camera, pose: [1, 1, 0], history: history, emitted: 360,
            showRays: true, showHits: true, showTrail: true, changedParts: [:])
          renderer.show(scene)
          renderer.apply(theme: theme, in: view)
          renderer.drawFrame(view)
          // The echoes and, apart from them, the mirrored one.
          let echoes = renderer.scene!.rootNode.childNodes.filter {
            $0.renderingOrder == SceneOrder.echo && $0.geometry != nil
          }
          precondition(echoes.count == 2, "The mirrored echo is not drawn apart: \(echoes.count)")
          frames += 1
        }
      }
    }
    print("SCENE_FRAMES_OK \(frames) frames, grid and meshed scenes, both appearances, a mirrored ray")
  }
}
