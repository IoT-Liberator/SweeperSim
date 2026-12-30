// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

/// The cloud's points as they are drawn: chunks of a fixed size, of which a
/// full one never changes.
struct CloudRows {
  /// Rows of another generation are other points.
  var generation: Int
  var count: Int
  /// The rows from the start of a chunk on, to its end at most.
  var rows: (Int) -> ArraySlice<sweepersim_cloud_point_v1>
}

/// The point cloud in the scene: a node of point primitives for every chunk.
/// A full chunk's geometry is built once, only the last one again.
@MainActor final class CloudLayer {
  /// A point's size in metres, and its radius on screen whatever the zoom.
  static let size = 0.008, screenRadius = 1.0...3.0
  let root = SCNNode()
  private var generation = 0
  /// How many points each node has.
  private var built = [Int]()
  /// For what the scanner saw straight, and by way of a pane. Every chunk has
  /// these two, so that a change of them reaches all.
  private let materials = [surface(0), surface(0)]

  /// Show `cloud`, or nothing; what was built stays for the next time.
  func update(_ cloud: CloudRows?, depth: LidarDepth, backdrop: SceneBackdrop) {
    root.isHidden = cloud == nil
    guard let cloud else { return }
    for (material, colour) in zip(materials, [backdrop.cloud, backdrop.mirrored]) {
      material.diffuse.contents = paint(colour)
      // As the echo points: over everything from straight above.
      material.readsFromDepthBuffer = depth.testsPoints
      material.writesToDepthBuffer = depth.testsPoints
    }
    root.simdPosition = SIMD3<Float>(depth.lift(LidarDepth.pointBias(radius: Self.size)))
    let size = PointCloud.chunkSize, chunks = (cloud.count + size - 1) / size
    if generation != cloud.generation || chunks < built.count {
      generation = cloud.generation
      root.childNodes.forEach { $0.removeFromParentNode() }
      built = []
    }
    for i in 0..<chunks {
      if i == built.count {
        let node = SCNNode()
        node.renderingOrder = SceneOrder.cloud
        root.addChildNode(node)
        built.append(0)
      }
      let count = min(size, cloud.count - i * size)
      if built[i] == count { continue }
      built[i] = count
      root.childNodes[i].geometry = geometry(cloud.rows(i * size))
    }
  }

  private func geometry(_ chunk: ArraySlice<sweepersim_cloud_point_v1>) -> SCNGeometry {
    let stride = MemoryLayout<sweepersim_cloud_point_v1>.stride
    let source = SCNGeometrySource(
      data: chunk.withUnsafeBytes { Data($0) }, semantic: .vertex, vectorCount: chunk.count,
      usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0, dataStride: stride)
    var indices = [[UInt32](), [UInt32]()]
    for (i, point) in chunk.enumerated() {
      indices[point.kind & SWEEPERSIM_CLOUD_MIRRORED == 0 ? 0 : 1].append(UInt32(i))
    }
    // An element without points is left out, and its material with it.
    let kinds = indices.indices.filter { !indices[$0].isEmpty }
    let elements = kinds.map { kind in
      let element = SCNGeometryElement(indices: indices[kind], primitiveType: .point)
      element.pointSize = Self.size
      element.minimumPointScreenSpaceRadius = Self.screenRadius.lowerBound
      element.maximumPointScreenSpaceRadius = Self.screenRadius.upperBound
      return element
    }
    let geometry = SCNGeometry(sources: [source], elements: elements)
    geometry.materials = kinds.map { materials[$0] }
    return geometry
  }
}
