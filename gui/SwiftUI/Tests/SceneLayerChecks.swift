// SPDX-License-Identifier: Apache-2.0
import Foundation
import SceneKit

/// Every layer of the shared list has a switch here.
func checkSceneLayerList() {
  let groups = SceneLayerKind.groups
  let named = SharedData.layerGroups.map(\.count)
  precondition(groups.map(\.count) == named, "the app has no switch for some of \(SharedData.layerGroups)")
  precondition(groups.flatMap { $0 }.count == SceneLayerKind.allCases.count, "a switch is not listed")
  print("SCENE_LAYERS_OK \(SharedData.layerGroups)")
}

/// The scanner's see-through rays keep their deep colour over a pale floor.
func checkRaysOnPaleFloor() {
  guard let device = MTLCreateSystemDefaultDevice() else { return }
  let world = SCNScene()
  let backdrop = SceneBackdrop(theme: .day, mesh: true)
  let ray = SceneLayer.rayNear
  for (material, order) in [(surface(0xe8e5da), 0), (ray.material(.day, backdrop), ray.order)] {
    let plane = SCNPlane(width: 2, height: 2)
    plane.materials = [material]
    let node = SCNNode(geometry: plane)
    // As the scene orders them: the rays after the house.
    node.renderingOrder = order
    node.simdPosition.z = order == 0 ? 0 : 0.1
    world.rootNode.addChildNode(node)
  }
  let lens = SCNNode()
  lens.camera = SCNCamera()
  lens.camera?.usesOrthographicProjection = true
  lens.camera?.orthographicScale = 0.5
  lens.simdPosition = SIMD3(0, 0, 5)
  world.rootNode.addChildNode(lens)
  let renderer = SCNRenderer(device: device)
  renderer.scene = world
  renderer.pointOfView = lens
  let picture = renderer.snapshot(atTime: 0, with: CGSize(width: 20, height: 20), antialiasingMode: .none)
  let pixels = NSBitmapImageRep(data: picture.tiffRepresentation!)!
  let seen = pixels.colorAt(x: pixels.pixelsWide / 2, y: pixels.pixelsHigh / 2)!.usingColorSpace(.sRGB)!
  precondition(seen.redComponent < 0.5, "a ray over a pale floor is pale itself: \(seen)")
  print("RAY_COLOUR_OK \(seen.redComponent) \(seen.greenComponent) \(seen.blueComponent)")
}
