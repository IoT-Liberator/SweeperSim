// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
import SceneKit
import simd

/// Orthographic camera: +Z up, metres in the same frame as the Rust scanner.
/// Also used for screen-space labels and inverse picking onto the floor.
struct SceneProjection {
  let size: CGSize
  var center: CGPoint
  let azimuth, elevation, span: Double
  /// The camera is centred on the robot (the pose it was made with).
  let follows: Bool
  init(
    sceneFile: SceneFile, size: CGSize, pose: [Double], quarter: Int, overhead: Bool, zoom: Double,
    pan: CGSize, follow: Bool, fixedCentre: SIMD2<Double>? = nil
  ) {
    self.size = size
    follows = follow
    let a = overhead ? 0.0 : Double.pi / 4 + Double(quarter) * Double.pi / 2
    let e = overhead ? Double.pi / 2 : atan(1 / sqrt(2.0))
    let w = Double(sceneFile.width) * sceneFile.cell
    let h = Double(sceneFile.height) * sceneFile.cell
    let spanX = w * abs(cos(a)) + h * abs(sin(a))
    let spanY = (w * abs(sin(a)) + h * abs(cos(a))) * sin(e) + 0.4
    let aspect = max(size.width, 1) / max(size.height, 1)
    let extent = max(spanY, spanX / aspect) * 1.045
    span = (follow || fixedCentre != nil ? max(4.5, 6.6 / aspect) : extent) / zoom
    azimuth = a
    elevation = e
    let unit = span / max(1, size.height)
    let dx = -pan.width * unit
    let dy = pan.height * unit / sin(e)
    center = CGPoint(
      x: (follow ? pose[0] : fixedCentre?.x ?? w / 2) + dx * cos(a) - dy * sin(a),
      y: (follow ? pose[1] : fixedCentre?.y ?? h / 2) + dx * sin(a) + dy * cos(a))
  }
  var px: Double { max(size.height, 1) / span }
  /// The same view with its centre moved by `dx`, `dy` scene metres: where
  /// the camera is while it follows a robot that is not where it was sampled.
  func shifted(dx: Double, dy: Double) -> SceneProjection {
    var camera = self
    camera.center.x += dx
    camera.center.y += dy
    return camera
  }
  func project(_ x: Double, _ y: Double, _ z: Double = 0) -> CGPoint {
    let a = azimuth
    let e = elevation
    let dx = x - center.x
    let dy = y - center.y
    return CGPoint(
      x: size.width / 2 + px * (cos(a) * dx + sin(a) * dy),
      y: size.height / 2 - px * ((-sin(a) * dx + cos(a) * dy) * sin(e) + cos(e) * z))
  }
  var matrix: simd_float4x4 {
    let a = Float(azimuth)
    let e = Float(elevation)
    let right = SIMD4<Float>(cos(a), sin(a), 0, 0)
    let up = SIMD4<Float>(-sin(a) * sin(e), cos(a) * sin(e), cos(e), 0)
    let back = SIMD4<Float>(sin(a) * cos(e), -cos(a) * cos(e), sin(e), 0)
    let eye = SIMD4<Float>(Float(center.x), Float(center.y), 0, 1) + back * 40
    return simd_float4x4(columns: (right, up, back, eye))
  }
}
