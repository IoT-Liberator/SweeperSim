// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit

/// Broad studio panels reflected in the enamel, spun trim and dark optical
/// glass. Evaluate per fragment so highlights travel as the viewer orbits.
@MainActor enum StudioFinish {
  /// Where a material keeps the amount its softboxes were given.
  static let softboxKey = "softbox"

  /// Panoramic strip lights move across the glass and metal as the view orbits.
  static let studio = NSImage(size: NSSize(width: 256, height: 128), flipped: false) { rect in
    let levels: [CGFloat] = [0.09, 0.16, 0.92, 0.1, 0.55, 0.1, 0.8, 0.15, 0.88, 0.15, 0.85, 0.12, 0.09]
    NSGradient(colors: levels.map { NSColor(white: $0, alpha: 1) })?.draw(in: rect, angle: 0)
    NSGradient(colors: [.darkGray, .clear, .clear, .darkGray])?.draw(in: rect, angle: 90)
    return true
  }

  static func softboxes(_ material: SCNMaterial, amount: Float) {
    material.setValue(amount, forKey: softboxKey)
    material.shaderModifiers = [.surface: """
      #pragma body
      float3 ray = reflect(-_surface.view, _surface.normal);
      float u = ray.x - 0.38 * ray.z;
      float wide = 1.0 - smoothstep(0.022, 0.115, abs(u - 0.13));
      float strip = 1.0 - smoothstep(0.012, 0.048, abs(u + 0.57));
      float3 sky = float3(0.83, 0.91, 1.0) * (0.25 + 0.75 * abs(ray.y));
      _surface.emission.rgb += sky * (wide + strip + 0.14 * max(ray.y, 0.0)) * \(amount);
      """]
  }
}
