// SPDX-License-Identifier: Apache-2.0

/// The layers of the scene, as gui/shared/data/layers.json names, orders and
/// groups them.
enum SceneLayerKind: String, CaseIterable {
  case trail
  case mainBrush = "main_brush"
  case sideBrush = "side_brush"
  case lidar, cloud
  case robotMap = "robot_map"
  case contacts, zones

  static let groups = SharedData.layerGroups.map { $0.compactMap(SceneLayerKind.init) }
}
