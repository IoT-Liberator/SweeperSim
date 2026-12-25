// SPDX-License-Identifier: Apache-2.0
import SceneKit

/// The house scene's robot as discs, for comparing pictures.
func sceneDisks(_ geometry: RobotGeometry) -> SCNNode {
  let root = sceneRobot(geometry)
  func disk(_ radius: Double, _ height: Double, _ z: Double, _ color: Int, _ x: Double = 0) {
    let body = SCNCylinder(radius: radius, height: height)
    body.radialSegmentCount = 64
    body.materials = [surface(color)]
    let node = SCNNode(geometry: body)
    node.simdEulerAngles.x = .pi / 2
    node.simdPosition = vec(x, 0, z)
    root.addChildNode(node)
  }
  let radius = geometry.radius
  let ahead = Double(geometry.shellCentre(x: 0, y: 0, yaw: 0).x)
  disk(radius, 0.064, 0.036, 0x162b42, ahead)
  disk(radius - 0.0015, 0.019, 0.058, 0xd4e1f1, ahead)
  disk(radius - 0.0075, 0.009, 0.072, 0xffffff, ahead)
  if let lidar = geometry.lidar, let turret = lidar.turretRadius {
    disk(turret + 0.008, 0.014, 0.083, 0x284464, lidar.position[0] + ahead)
    disk(turret, 0.0065, 0.09325, 0xff754b, lidar.position[0] + ahead)
  }
  return root
}
