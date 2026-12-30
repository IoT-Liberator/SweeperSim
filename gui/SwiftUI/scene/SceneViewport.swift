// SPDX-License-Identifier: Apache-2.0
import SceneKit
import SwiftUI

/// The scene as a SwiftUI view: what a frame is drawn from.
struct SceneViewport: NSViewRepresentable {
  let sceneFile: SceneFile
  let camera: SceneProjection
  let pose: [Double]
  let history: ScanHistory
  let emitted: UInt64  // Drives redraws even when the chassis is stationary.
  let showRays, showHits: Bool
  let showTrail: Bool
  /// A scene that is not on screen skips its frames.
  var active = true
  /// Where the robot, the follow camera and the scanner's beam come from at
  /// the display's rate. Without one the scene draws the sample it is given.
  var source: PoseSource?
  var softReader: SoftSkinFeed?
  /// The drawn figures of the robot. Its scanner height stands in for a run
  /// that has no measured one.
  var geometry: RobotGeometry?
  /// The description of the robot, whose model stands in the scene.
  var robot: URL?
  /// The removable parts a hand has put on that robot or taken off it.
  var changedParts: [String: Bool]
  /// Gets why a mesh file of `robot` is not drawn.
  var meshFault: (@MainActor (String?) -> Void)?
  /// Hears whether the station's model stands in the scene.
  var stationShown: (@MainActor (Bool) -> Void)?
  var robotMap: RobotMapLayer.Input?
  /// The bumper's arc is shown, round the front of the shell.
  var bumped = false
  /// The run's point cloud, while it is shown.
  var cloud: CloudRows?
  var brushes: BrushLayer?
  var showMainBrush = false, showSideBrush = false
  /// The robot's map over the scene: what is behind it, not the window's appearance.
  var mapColour: Int { SceneBackdrop(theme: theme, mesh: sceneFile.hasDisplay).map }
  /// Whether the map's room tints go on dark paint.
  var mapBackdropDark: Bool { SceneBackdrop(theme: theme, mesh: sceneFile.hasDisplay).isDark }
  @Environment(\.colorScheme) private var colorScheme

  private var theme: SceneTheme {
    colorScheme == .light ? .day : .night
  }
  func makeNSView(context: Context) -> SCNView {
    SceneRenderer(sceneFile: sceneFile, theme: theme, geometry: geometry, robot: robot, meshFault: meshFault,
      stationShown: stationShown)
  }
  func updateNSView(_ nsView: SCNView, context: Context) {
    guard let renderer = nsView as? SceneRenderer else { return }
    renderer.show(onScreen: active)
    guard active else { return }
    renderer.show(sceneFile)
    renderer.apply(theme: theme, in: self)
    renderer.drawFrame(self)
  }
}
