// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

/// One mesh in map metres. Both the rest shape and the live triangles
/// come from the engine, so no contact law or shape parser runs in the UI.
/// Each record is ten floats: kind (1 sack, 2 upholstery), then A, B and C.
@MainActor final class SoftSkinLayer {
  private let node = SCNNode()
  private var buffer = [Float]()
  private var displayed = [Float]()
  private var preview: NativeRuntime.SoftPreview?
  weak var reader: PhysicsReader? {
    didSet {
      guard let reader, reader !== oldValue, let preview else { return }
      do {
        display(try reader.preview(preview))
      } catch {
        // Never keep a preview from a different runtime on screen.
        display([])
        NSLog("Soft preview: %@", error.localizedDescription)
      }
    }
  }

  func show(_ preview: NativeRuntime.SoftPreview?, in root: SCNNode) {
    reader = nil
    self.preview = preview
    node.removeFromParentNode()
    node.geometry = nil
    displayed = []
    guard let preview else {
      buffer = []
      return
    }
    root.addChildNode(node)
    if buffer.isEmpty { buffer = Array(repeating: 0, count: NativeRuntime.SoftPreview.capacity * 10) }
    display(preview.triangles)
  }

  private func display(_ triangles: [Float]) {
    guard displayed != triangles else { return }
    displayed = triangles
    SCNTransaction.begin()
    SCNTransaction.disableActions = true
    node.geometry = Self.geometry(displayed)
    SCNTransaction.commit()
  }

  /// Called on the existing 20 Hz scene watch, even with a still robot
  /// (foam may be recovering). A miss or a stopped run holds the last skin.
  func refresh() -> Bool {
    guard !buffer.isEmpty, let reader else { return false }
    let count = reader.readSoft(into: &buffer)
    guard count >= 0, count <= NativeRuntime.SoftPreview.capacity else { return false }
    let data = buffer.prefix(Int(count) * 10)
    guard !displayed.elementsEqual(data) else { return false }
    display(Array(data))
    return true
  }

  /// Flat facet shading keeps local changes of slope visible without
  /// changing the house's lighting, materials or depth policy.
  private static func geometry(_ data: [Float]) -> SCNGeometry? {
    guard !data.isEmpty else { return nil }
    func rgb(_ colour: NSColor) -> Vec {
      let c = colour.usingColorSpace(.sRGB) ?? .gray
      return Vec(Float(c.redComponent), Float(c.greenComponent), Float(c.blueComponent))
    }
    let sack = rgb(.systemBrown), foam = rgb(.systemGray)
    let light = simd_normalize(Vec(-0.4, -0.65, 1))
    var vertices = [Vec](), colours = [SIMD4<Float>]()
    vertices.reserveCapacity(data.count / 10 * 3)
    colours.reserveCapacity(data.count / 10 * 3)
    func point(_ i: Int) -> Vec { Vec(data[i], data[i + 1], data[i + 2]) }
    for i in stride(from: 0, to: data.count, by: 10) {
      let a = point(i + 1), b = point(i + 4), c = point(i + 7)
      let n = simd_cross(b - a, c - a)
      let slope = abs(simd_dot(n, light)) / max(simd_length(n), Float.leastNormalMagnitude)
      let tint = SIMD4((data[i] == 1 ? sack : foam) * (0.62 + 0.38 * slope), 1)
      vertices.append(a); vertices.append(b); vertices.append(c)
      colours.append(tint); colours.append(tint); colours.append(tint)
    }
    let xyz = SCNGeometrySource(
      data: vertices.withUnsafeBytes { Data($0) }, semantic: .vertex, vectorCount: vertices.count,
      usesFloatComponents: true, componentsPerVector: 3, bytesPerComponent: 4, dataOffset: 0,
      dataStride: MemoryLayout<Vec>.stride)
    let rgba = SCNGeometrySource(
      data: colours.withUnsafeBytes { Data($0) }, semantic: .color, vectorCount: colours.count,
      usesFloatComponents: true, componentsPerVector: 4, bytesPerComponent: 4, dataOffset: 0,
      dataStride: MemoryLayout<SIMD4<Float>>.stride)
    let faces = SCNGeometryElement(indices: Array(0..<UInt32(vertices.count)), primitiveType: .triangles)
    let mesh = SCNGeometry(sources: [xyz, rgba], elements: [faces])
    let fabric = SCNMaterial()
    fabric.lightingModel = .constant
    fabric.diffuse.contents = NSColor.white
    fabric.isDoubleSided = true
    mesh.materials = [fabric]
    return mesh
  }
}
