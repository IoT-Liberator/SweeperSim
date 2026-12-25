// SPDX-License-Identifier: Apache-2.0
import AppKit

/// The repository has no label artwork. A user can show their own plate:
/// `SWEEPERSIM_LABEL_SVG` or the `LabelSVG` user default names the SVG file.
enum RatingPlate {
  @MainActor static let artwork: NSImage? = {
    guard let file = ProcessInfo.processInfo.environment["SWEEPERSIM_LABEL_SVG"]
      ?? UserDefaults.standard.string(forKey: "LabelSVG"), !file.isEmpty
    else { return nil }
    let source = URL(fileURLWithPath: file)
    guard let svg = NSImage(contentsOf: source) else { return nil }

    // The SVG's 100 × 30 mm artboard includes a 0.5 mm white margin
    // around the cut line. Render the trimmed vector at 40 pixels per mm.
    let full = NSRect(origin: .zero, size: svg.size)
    let cut = full.insetBy(dx: full.width / 200, dy: full.height / 60)
    guard let bitmap = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: 3960, pixelsHigh: 1160,
      bitsPerSample: 8, samplesPerPixel: 4, hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB,
      bytesPerRow: 0, bitsPerPixel: 0), let graphics = NSGraphicsContext(bitmapImageRep: bitmap) else { return nil }
    NSGraphicsContext.saveGraphicsState()
    defer { NSGraphicsContext.restoreGraphicsState() }
    NSGraphicsContext.current = graphics
    graphics.imageInterpolation = .high
    svg.draw(in: NSRect(origin: .zero, size: bitmap.size), from: cut, operation: .copy, fraction: 1)
    let texture = NSImage(size: bitmap.size)
    texture.addRepresentation(bitmap)
    return texture
  }()
}
