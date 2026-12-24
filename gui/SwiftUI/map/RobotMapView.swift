// SPDX-License-Identifier: Apache-2.0
import SwiftUI

// The robot's own map (SLAM): pictures of its grid, the map in its own frame,
// its walls and path laid over the scene, and the three-pane comparison.
// The model is `RobotMapModel` in LinuxPanel.swift.

enum RobotMapText {
  static func orientation(_ fit: RobotMapFit?) -> String {
    guard let fit else { return L.mapNotTurned }
    return L.mapTurned(deg: String(format: "%.1f", fit.rotation * 180 / .pi))
  }
  static func unreadable(_ reason: String) -> String {
    let why =
      switch reason {
      case "kernel": L.mapReasonKernel
      case "ambiguous": L.mapReasonAmbiguous
      case "busy": L.mapReasonBusy
      case "swapped": L.mapReasonSwapped
      case "corrupt": L.mapReasonCorrupt
      case "size": L.mapReasonSize
      default: reason
      }
    return L.mapCannotRead(reason: why)
  }

  /// What the map's state is, in words; nil when there is a map to show.
  static func state(_ map: RobotMapModel, running: Bool) -> String? {
    switch map.status {
    case nil: return running ? L.mapWaiting : L.mapNone
    case .none?: return L.mapNotCreated
    case .empty?: return map.grid == nil ? L.mapEmpty : nil
    case .unreadable(let reason)?: return map.grid == nil ? unreadable(reason) : nil
    case .ok?: return map.grid == nil ? L.mapWaiting : nil
    }
  }

  /// The line under the map: its size and age, or why there is none.
  static func line(_ map: RobotMapModel, running: Bool) -> String {
    if let state = state(map, running: running) { return state }
    var parts = [String]()
    if let grid = map.grid {
      parts.append(L.mapWallCells(n: grid.walls))
    }
    if let rooms = map.rooms { parts.append(L.mapRoomCount(n: rooms.labels.count)) }
    parts.append(L.mapPathPoints(n: map.path.count))
    if map.pathGap { parts.append(L.mapIncomplete) }
    if case .unreadable(let reason)? = map.status { parts.append(unreadable(reason)) }
    if let t = map.time { parts.append("T+ \(formatClock(t))") }
    return parts.joined(separator: " · ")
  }

  /// How well the robot's map lines up with the scene, or why it does not yet.
  static func alignment(_ map: RobotMapModel) -> String {
    if let fit = map.fit {
      return L.mapAligned(
        n: fit.pairs, rms: String(format: "%.1f", fit.rms * 100), peak: String(format: "%.1f", fit.peak * 100),
        deg: String(format: "%.1f", fit.rotation * 180 / .pi))
    }
    if map.pairCount < RobotMapModel.minimumPairs {
      return L.mapPosesWanted(n: map.pairCount, m: RobotMapModel.minimumPairs)
    }
    return L.mapMoveFurther
  }

  /// The map for a screen reader.
  static func description(_ map: RobotMapModel, running: Bool) -> String {
    guard let grid = map.grid else { return "\(L.mapTitle): \(line(map, running: running))" }
    let w = Double(grid.width) * RobotMapGrid.cellMM / 1000
    let h = Double(grid.height) * RobotMapGrid.cellMM / 1000
    var text = L.mapMapped(
      title: L.mapTitle, width: String(format: "%.1f", w), height: String(format: "%.1f", h),
      walls: L.mapWallCells(n: grid.walls), path: L.mapPathPoints(n: map.path.count))
    if let rooms = map.rooms { text += ", " + L.mapRoomCount(n: rooms.labels.count) }
    if let pose = map.pose, pose.valid {
      text += ", " + L.mapBelieved(x: String(format: "%.2f", pose.x / 1000), y: String(format: "%.2f", pose.y / 1000))
    }
    return text + "."
  }
}

/// The tints of the robot's rooms, by room number: pale on light paint and
/// deep on dark, so that the robot's walls, path and the room numbers keep
/// their contrast on every one (`checkMapContrast`).
enum RobotRoomTint {
  static let light = [0xffd6d6, 0xffe9b0, 0xd6f0c2, 0xc5ecf0, 0xd5ddff, 0xeed5fb, 0xffd9ec, 0xe2e6c4]
  static let dark = [0x5c2b33, 0x5a4316, 0x2c4d26, 0x174a52, 0x2c3a70, 0x4a2d68, 0x65294a, 0x454a1e]
  static func index(_ room: Int) -> Int { (max(room, 1) - 1) % light.count }
  static func colour(_ room: Int, dark isDark: Bool) -> Int { (isDark ? dark : light)[index(room)] }
  /// Opacity of the tint over the scene and in the 3D map layer.
  static let overHouse = 0.55, inScene = 0.45
}

/// The colours: the scene and the robot's grid in the scene's style, what
/// the robot believes (its walls over the scene, its path and pose) in the
/// Linux domain's amber, since its own application on Linux made it.
struct RobotMapPalette {
  let theme: SceneTheme
  let dark: Bool

  init(_ scheme: ColorScheme) {
    dark = scheme == .dark
    theme = dark ? .night : .day
  }

  static let onDark = 0xFFB568, onLight = 0xB45309
  var believed: Int { dark ? Self.onDark : Self.onLight }
  /// Free cells of the robot's map. The day scene's floor is too close to
  /// its void for a map that is all floor and void.
  var free: Int { dark ? theme.defaultRoom : 0xf8fafc }
  /// The scene when the robot's map lies over it: walls receded.
  var mutedWall: Int { dark ? 0x56677a : 0xb9c4d0 }

  func color(_ rgb: Int, _ alpha: Double = 1) -> Color {
    Color(
      .sRGB, red: Double(rgb >> 16) / 255, green: Double((rgb >> 8) & 255) / 255,
      blue: Double(rgb & 255) / 255, opacity: alpha)
  }
  /// The plate under a room number, and its digits.
  var plate: Int { dark ? 0x1c2128 : 0xffffff }
  var plateText: Int { dark ? 0xffffff : 0x1c2128 }
  var believedColor: Color { color(believed) }
  var trailColor: Color { color(theme.trail) }
}

/// What is really behind the drawings the scene lays over the scene: the
/// robot's map, the trail and the brushes. A scene made from a grid takes the
/// scene theme (night or day). A scene with a mesh draws
/// the mesh's own surfaces, light in both appearances, whatever the theme.
struct SceneBackdrop {
  let theme: SceneTheme
  let mesh: Bool

  init(theme: SceneTheme, mesh: Bool) {
    self.theme = theme
    self.mesh = mesh
  }

  /// Dark enough that light paint reads on it.
  var isDark: Bool { !mesh && theme.background == SceneTheme.night.background }

  /// The robot's map: the Linux domain's amber, light over a dark floor, deep
  /// over a light one (burnt orange on the day theme; rust on the pale mesh
  /// surfaces, where the day's orange is only 2:1 to 4:1).
  var map: Int { mesh ? Self.rust : isDark ? RobotMapPalette.onDark : RobotMapPalette.onLight }
  /// The true trail: the theme's blue, a deep blue over the mesh's surfaces.
  var trail: Int { mesh ? Self.deepBlue : theme.trail }

  static let rust = 0x6c2e06
  static let deepBlue = 0x083a8a
  /// The light surfaces of the default scene mesh that the layers lie on, from its
  /// display file (floors, tiles, pale planks, wall faces), 0x9a9181 darkest.
  /// The dark planks (0x92683f to 0xa27c57) are not among them: no single
  /// amber is 3:1 to a brown of its own hue and to cream.
  static let meshSurfaces = [
    0x9a9181, 0xd1c4af, 0xacaaa1, 0xe8e5da, 0xb9b6b0, 0xa4a29b, 0xcac7bd, 0xaba197, 0xe7dacc,
    0xa79b90, 0xe1d2c3, 0xaa9e90, 0xe5d6c3, 0xc1beb6, 0xdedbd2, 0xfaf6ee, 0xd19c68, 0xdba978,
    0xc68e58, 0xd2a173, 0xcd9562, 0xb69b7e,
  ]
  /// What the layers lie on in this backdrop.
  var surfaces: [Int] {
    mesh ? Self.meshSurfaces : theme.rooms + [theme.defaultRoom, theme.background, theme.void]
  }
}

/// Pictures of the grids, one pixel per cell, made once per grid and look.
/// Row 0 of a picture is the grid's lowest row: drawing goes through a
/// transform that turns cells into view points, flip included.
@MainActor final class RobotMapPictures {
  static let shared = RobotMapPictures()

  enum Style: Hashable {
    /// Walls, free and unknown cells as the scene draws a scene.
    case own
    /// Walls and a light wash over free cells.
    case wallsAndFree
  }

  private struct MapKey: Hashable {
    let revision, rooms: Int
    let style: Style
    let dark: Bool
  }
  private struct SceneKey: Hashable {
    /// Even a reload at the same path can change the mesh.
    let scene: UUID
    let dark, muted: Bool
  }
  private var maps = [MapKey: CGImage]()
  private var houses = [SceneKey: CGImage]()

  func map(_ model: RobotMapModel, style: Style, palette: RobotMapPalette) -> CGImage? {
    guard let grid = model.grid else { return nil }
    let key = MapKey(revision: model.gridRevision, rooms: model.roomsRevision, style: style, dark: palette.dark)
    if let image = maps[key] { return image }
    if maps.keys.contains(where: { $0.revision != model.gridRevision }) {
      maps = maps.filter { $0.key.revision == model.gridRevision }
    }
    let t = palette.theme
    let colours: [UInt32?]
    switch style {
    case .own:
      colours = [nil, rgba(t.wallCap), rgba(palette.free), rgba(t.wallLeft)]
    case .wallsAndFree:
      colours = [nil, rgba(palette.believed), rgba(palette.believed, 0.22), rgba(palette.believed, 0.6)]
    }
    let rooms = model.rooms
    let tintAlpha = style == .own ? 1 : RobotRoomTint.overHouse
    let tints = (0..<RobotRoomTint.light.count).map { rgba(RobotRoomTint.colour($0 + 1, dark: palette.dark), tintAlpha) }
    let image = raster(width: grid.width, height: grid.height) { i in
      let kind = grid.cells[i] & 3
      if kind >= RobotMapGrid.free, let rooms {
        let room = rooms.room(column: grid.x + i % grid.width, row: grid.y + i / grid.width)
        if room > 0 { return tints[RobotRoomTint.index(room)] }
      }
      return colours[Int(kind)]
    }
    maps[key] = image
    return image
  }

  func scenePicture(_ sceneFile: SceneFile, scan: ReferenceScan?, palette: RobotMapPalette, muted: Bool = false) -> CGImage? {
    guard sceneFile.mesh == nil || scan != nil else { return nil }
    let key = SceneKey(scene: sceneFile.comparison.id, dark: palette.dark, muted: muted)
    if let image = houses[key] { return image }
    houses = houses.filter { $0.key.scene == key.scene }
    let t = palette.theme
    let wall = rgba(muted ? palette.mutedWall : t.wallCap)
    let image: CGImage?
    if let scan {
      let free = rgba(palette.free)
      image = raster(width: scan.width, height: scan.height) { i in
        switch scan.cells[i] {
        case RobotMapGrid.wall: wall
        case RobotMapGrid.free: free
        default: nil
        }
      }
    } else {
      let cells = Array(sceneFile.grid.utf8)
      let rooms = t.rooms.map { rgba($0) }
      let floor = rgba(t.defaultRoom)
      image = raster(width: sceneFile.width, height: sceneFile.height) { i in
        switch cells[i] {
        case 35: wall  // #
        case 63: nil  // ?
        case 65...74: muted ? floor : rooms[Int(cells[i]) - 65]
        default: floor
        }
      }
    }
    houses[key] = image
    return image
  }

  /// Premultiplied RGBA in memory order.
  private func rgba(_ rgb: Int, _ alpha: Double = 1) -> UInt32 {
    let a = alpha
    let r = UInt32((Double(rgb >> 16) * a).rounded())
    let g = UInt32((Double((rgb >> 8) & 255) * a).rounded())
    let b = UInt32((Double(rgb & 255) * a).rounded())
    return r | g << 8 | b << 16 | UInt32((255 * a).rounded()) << 24
  }

  private func raster(width: Int, height: Int, pixel: (Int) -> UInt32?) -> CGImage? {
    var pixels = [UInt32](repeating: 0, count: width * height)
    for i in pixels.indices { pixels[i] = pixel(i) ?? 0 }
    let data = pixels.withUnsafeBytes { Data($0) } as CFData
    guard let provider = CGDataProvider(data: data) else { return nil }
    return CGImage(
      width: width, height: height, bitsPerComponent: 8, bitsPerPixel: 32,
      bytesPerRow: width * 4, space: CGColorSpace(name: CGColorSpace.sRGB)!,
      // Bytes R, G, B, A in memory: what `rgba` puts in a little-endian word.
      bitmapInfo: CGBitmapInfo(rawValue: CGImageAlphaInfo.premultipliedLast.rawValue),
      provider: provider, decode: nil, shouldInterpolate: false, intent: .defaultIntent)
  }
}

/// Drawing helpers shared by the inset and the comparison.
enum RobotMapDrawing {
  /// A picture whose pixel (u, v) is cell (u, v), through `transform` (cells to points).
  static func cells(_ image: CGImage, _ transform: CGAffineTransform, in context: GraphicsContext) {
    var context = context
    context.concatenate(transform)
    context.draw(
      Image(decorative: image, scale: 1).interpolation(.none),
      in: CGRect(x: 0, y: 0, width: image.width, height: image.height))
  }

  /// A polyline of map-frame millimetres (or scene metres), through `transform`.
  static func line(
    _ points: [SIMD2<Double>], _ transform: CGAffineTransform, color: Color, width: Double,
    in context: GraphicsContext
  ) {
    guard points.count > 1 else { return }
    var path = Path()
    path.addLines(points.map { CGPoint(x: $0.x, y: $0.y).applying(transform) })
    context.stroke(path, with: .color(color), style: StrokeStyle(lineWidth: width, lineCap: .round, lineJoin: .round))
  }

  /// A pointed marker at `at` heading `yaw`, both in the frame `transform` takes.
  static func marker(
    at: SIMD2<Double>, yaw: Double, reach: Double, _ transform: CGAffineTransform, color: Color,
    size: Double = 7, in context: GraphicsContext
  ) {
    let centre = CGPoint(x: at.x, y: at.y).applying(transform)
    let ahead = CGPoint(x: at.x + reach * cos(yaw), y: at.y + reach * sin(yaw)).applying(transform)
    let length = max(hypot(ahead.x - centre.x, ahead.y - centre.y), 1e-9)
    let d = CGPoint(x: (ahead.x - centre.x) / length, y: (ahead.y - centre.y) / length)
    var shape = Path()
    shape.move(to: CGPoint(x: centre.x + d.x * size * 1.6, y: centre.y + d.y * size * 1.6))
    shape.addLine(to: CGPoint(x: centre.x - d.x * size + d.y * size, y: centre.y - d.y * size - d.x * size))
    shape.addLine(to: CGPoint(x: centre.x - d.x * size * 0.4, y: centre.y - d.y * size * 0.4))
    shape.addLine(to: CGPoint(x: centre.x - d.x * size - d.y * size, y: centre.y - d.y * size + d.x * size))
    shape.closeSubpath()
    context.fill(shape, with: .color(color))
    context.stroke(shape, with: .color(.white.opacity(0.85)), lineWidth: 1)
  }

  /// Each room's number on a small plate, at a cell inside the room.
  static func roomNumbers(
    _ map: RobotMapModel, _ transform: CGAffineTransform, palette: RobotMapPalette, in context: GraphicsContext
  ) {
    guard let rooms = map.rooms else { return }
    for label in rooms.labels {
      let mm = rooms.centreMM(label)
      let at = CGPoint(x: mm.x, y: mm.y).applying(transform)
      let plate = CGRect(x: at.x - 8, y: at.y - 7, width: 16, height: 14)
      context.fill(Path(roundedRect: plate, cornerRadius: 4), with: .color(palette.color(palette.plate)))
      context.draw(
        Text("\(label.id)").font(.system(size: 10, weight: .bold).monospacedDigit())
          .foregroundStyle(palette.color(palette.plateText)), at: at, anchor: .center)
    }
  }

  /// Map-frame millimetres that hold the grid, the path and the pose.
  static func bounds(_ map: RobotMapModel) -> CGRect? {
    var points = map.path.map { CGPoint(x: $0.x, y: $0.y) }
    if let grid = map.grid {
      let corner = grid.cornerMM
      points.append(CGPoint(x: corner.x, y: corner.y))
      points.append(
        CGPoint(
          x: corner.x + Double(grid.width) * RobotMapGrid.cellMM,
          y: corner.y + Double(grid.height) * RobotMapGrid.cellMM))
    }
    if let pose = map.pose, pose.valid { points.append(CGPoint(x: pose.x, y: pose.y)) }
    guard let first = points.first else { return nil }
    var box = CGRect(origin: first, size: .zero)
    for point in points.dropFirst() { box = box.union(CGRect(origin: point, size: .zero)) }
    return box.insetBy(dx: -150, dy: -150)
  }

  /// Map-frame millimetres to points: `box` centred in `size` at `scale`
  /// points per millimetre (fitted when nil), with the map's y axis up.
  static func fitting(_ box: CGRect, in size: CGSize, scale: Double? = nil) -> CGAffineTransform {
    let s = scale ?? min(size.width / max(box.width, 1), size.height / max(box.height, 1))
    return CGAffineTransform(
      a: s, b: 0, c: 0, d: -s, tx: size.width / 2 - s * box.midX, ty: size.height / 2 + s * box.midY)
  }

  /// Turn the middle picture around its own centre before flipping Y for
  /// the canvas. No offset from the fit, and the same scale in all panes.
  static func middle(_ box: CGRect, in size: CGSize, scale: Double, fit: RobotMapFit?) -> CGAffineTransform {
    let centred = fitting(box, in: size, scale: scale)
    guard let fit else { return centred }
    return CGAffineTransform(translationX: -box.midX, y: -box.midY)
      .concatenating(CGAffineTransform(rotationAngle: fit.rotation))
      .concatenating(CGAffineTransform(translationX: box.midX, y: box.midY))
      .concatenating(centred)
  }

  /// The robot's map in its own frame: cells, path and pose through `transform`.
  static func own(
    _ map: RobotMapModel, image: CGImage?, _ transform: CGAffineTransform, palette: RobotMapPalette,
    in context: GraphicsContext
  ) {
    if let grid = map.grid, let image {
      cells(image, grid.cellTransform.concatenating(transform), in: context)
    }
    line(map.path, transform, color: palette.believedColor, width: 1.5, in: context)
    roomNumbers(map, transform, palette: palette, in: context)
    if let pose = map.pose, pose.valid {
      marker(
        at: SIMD2(pose.x, pose.y), yaw: pose.yaw, reach: 100, transform, color: palette.believedColor,
        in: context)
    }
  }

  /// The robot's cells over the scene, then the true path, then the believed
  /// path and pose on top, as compare.py layers them. Map millimetres go
  /// through the fit, then `scene` (metres to points).
  static func laid(
    _ map: RobotMapModel, image: CGImage?, fit: RobotMapFit, scene: CGAffineTransform,
    truePath: [SIMD2<Double>], palette: RobotMapPalette, in context: GraphicsContext
  ) {
    let transform = fit.transform.concatenating(scene)
    if let grid = map.grid, let image {
      cells(image, grid.cellTransform.concatenating(transform), in: context)
    }
    line(truePath, scene, color: palette.trailColor, width: 2, in: context)
    line(map.path, transform, color: palette.believedColor, width: 1.25, in: context)
    roomNumbers(map, transform, palette: palette, in: context)
    if let pose = map.pose, pose.valid {
      marker(
        at: SIMD2(pose.x, pose.y), yaw: pose.yaw, reach: 100, transform, color: palette.believedColor,
        size: 6, in: context)
    }
  }
}

/// The robot's map in its own frame, fitted to the view.
struct RobotMapPicture: View {
  let map: RobotMapModel
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let palette = RobotMapPalette(scheme)
    let image = RobotMapPictures.shared.map(map, style: .own, palette: palette)
    Canvas { context, size in
      guard let box = RobotMapDrawing.bounds(map) else { return }
      RobotMapDrawing.own(
        map, image: image, RobotMapDrawing.fitting(box, in: size), palette: palette, in: context)
    }
    // Unknown cells are clear: the scene's void shows through, as in the scene.
    .background(palette.color(palette.theme.void), in: RoundedRectangle(cornerRadius: 8))
  }
}

/// The comparison the inset opens: the scene with the true path, the robot's
/// own map with its believed path, and the robot's map laid over the scene,
/// all at one scale. A view of values, so that it can be drawn off screen.
struct RobotMapComparisonPanes: View {
  let map: RobotMapModel
  let sceneFile: SceneFile
  let scan: ReferenceScan?
  /// The true path and pose, scene metres.
  let trail: [CGPoint]
  let truePose: SIMD3<Double>?
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let palette = RobotMapPalette(scheme)
    let pictures = RobotMapPictures.shared
    let picture = pictures.scenePicture(sceneFile, scan: scan, palette: palette)
    let receded = pictures.scenePicture(sceneFile, scan: scan, palette: palette, muted: true)
    let own = pictures.map(map, style: .own, palette: palette)
    let laid = pictures.map(map, style: .wallsAndFree, palette: palette)
    let metres = SIMD2(Double(sceneFile.width), Double(sceneFile.height)) * sceneFile.cell
    let truePath = trail.map { SIMD2(Double($0.x), Double($0.y)) }
    HStack(alignment: .top, spacing: 12) {
      pane(L.mapPaneTrue) { context, size in
        let scene = sceneTransform(metres, size)
        if let picture { RobotMapDrawing.cells(picture, cellTransform.concatenating(scene), in: context) }
        RobotMapDrawing.line(truePath, scene, color: palette.trailColor, width: 2, in: context)
        if let truePose {
          RobotMapDrawing.marker(
            at: SIMD2(truePose.x, truePose.y), yaw: truePose.z, reach: 0.1, scene,
            color: palette.trailColor, size: 6, in: context)
        }
      }
      pane(L.mapPaneBelieved) { context, size in
        context.fill(Path(CGRect(origin: .zero, size: size)), with: .color(palette.color(palette.theme.void)))
        guard let box = RobotMapDrawing.bounds(map) else { return }
        // The scale of the scene panes, so that the three compare.
        let scale = min(size.width / metres.x, size.height / metres.y) / 1000
        RobotMapDrawing.own(
          map, image: own, RobotMapDrawing.middle(box, in: size, scale: scale, fit: map.fit), palette: palette,
          in: context)
      }
      .overlay {
        if let state = RobotMapText.state(map, running: true), map.grid == nil {
          Text(state).font(.callout).foregroundStyle(.secondary).multilineTextAlignment(.center)
            .padding()
        }
      }
      pane(L.mapPaneOver) { context, size in
        let scene = sceneTransform(metres, size)
        if let receded { RobotMapDrawing.cells(receded, cellTransform.concatenating(scene), in: context) }
        guard let fit = map.fit else { return }
        RobotMapDrawing.laid(
          map, image: laid, fit: fit, scene: scene, truePath: truePath, palette: palette, in: context)
      }
      .overlay {
        if map.fit == nil {
          Text(RobotMapText.alignment(map)).font(.callout).foregroundStyle(.secondary)
            .multilineTextAlignment(.center).padding(8)
            .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 8))
        }
      }
    }
  }

  /// A cell of the scene in scene metres.
  private var cellTransform: CGAffineTransform {
    let cell = scan?.cell ?? sceneFile.cell
    return CGAffineTransform(scaleX: cell, y: cell)
  }

  /// Scene metres to points: the whole scene centred, y up.
  private func sceneTransform(_ metres: SIMD2<Double>, _ size: CGSize) -> CGAffineTransform {
    RobotMapDrawing.fitting(
      CGRect(x: 0, y: 0, width: metres.x, height: metres.y), in: size)
  }

  private func pane(
    _ title: String, draw: @escaping (GraphicsContext, CGSize) -> Void
  ) -> some View {
    VStack(alignment: .leading, spacing: 6) {
      Text(title).font(.headline)
      Canvas { context, size in draw(context, size) }
        .aspectRatio(CGFloat(sceneFile.width) / CGFloat(sceneFile.height), contentMode: .fit)
        .background(RobotMapPalette(scheme).color(
          scan == nil ? RobotMapPalette(scheme).theme.background : RobotMapPalette(scheme).theme.void))
        .clipShape(RoundedRectangle(cornerRadius: 8))
        .accessibilityElement()
        .accessibilityLabel(Text(title))
        .accessibilityAddTraits(.isImage)
    }
    .frame(maxWidth: .infinity)
  }
}

/// The legend under the comparison: each mark with its words.
struct RobotMapLegend: View {
  var rooms = false
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let palette = RobotMapPalette(scheme)
    HStack(spacing: 18) {
      entry(L.mapTruePath) {
        Capsule().fill(palette.trailColor).frame(width: 22, height: 3)
      }
      entry(L.mapBelievedPath) {
        Capsule().fill(palette.believedColor).frame(width: 22, height: 1.5)
      }
      entry(L.mapWalls) {
        Rectangle().fill(palette.believedColor).frame(width: 8, height: 8)
      }
      entry(L.mapFreeSpace) {
        Rectangle().fill(palette.believedColor.opacity(0.22)).frame(width: 14, height: 10)
      }
      if rooms {
        entry(L.mapRooms) {
          HStack(spacing: 1) {
            ForEach(1...3, id: \.self) { room in
              Rectangle().fill(palette.color(RobotRoomTint.colour(room, dark: palette.dark))).frame(width: 6, height: 10)
            }
          }
          .overlay(Rectangle().strokeBorder(Color.secondary, lineWidth: 0.5))
        }
      }
    }
    .font(.callout)
  }

  private func entry<Mark: View>(_ title: String, @ViewBuilder mark: () -> Mark) -> some View {
    HStack(spacing: 6) {
      mark().frame(width: 24)
      Text(title)
    }
    .accessibilityElement(children: .combine)
  }
}

/// The sheet the inset opens: the three panes, live.
struct RobotMapComparison: View {
  @ObservedObject var run: LinuxRun
  let sceneFile: SceneFile?
  @State private var scan: ReferenceScan?
  @State private var failed = false
  @Environment(\.dismiss) private var dismiss

  var body: some View {
    VStack(alignment: .leading, spacing: 12) {
      HStack(alignment: .firstTextBaseline) {
        Text(L.mapCompareTitle).font(.title2.weight(.semibold))
        Text(L.mapSlam).font(.caption2.weight(.bold))
          .padding(.horizontal, 5).padding(.vertical, 1)
          .overlay(Capsule().strokeBorder(Color.secondary))
        Spacer()
        Text(RobotMapText.line(run.robotMap, running: run.running))
          .font(.callout).foregroundStyle(.secondary).monospacedDigit()
      }
      if let sceneFile {
        if sceneFile.mesh == nil || scan != nil {
          RobotMapComparisonPanes(
            map: run.robotMap, sceneFile: sceneFile, scan: scan, trail: run.poseTrail,
            truePose: run.livePose.map { SIMD3($0.x, $0.y, $0.yaw) })
        } else if failed {
          ContentUnavailableView(L.mapIdealFailed, systemImage: "house.slash")
        } else {
          ProgressView(L.mapComputing).frame(maxWidth: .infinity, maxHeight: .infinity)
            .task {
              let height = (try? run.geometry.get())?.lidar?.position[2]
              do { scan = try await sceneFile.comparison.load(sceneFile: sceneFile, scannerHeight: height) }
              catch { failed = true }
            }
        }
      } else {
        ContentUnavailableView(L.statusNoScene, systemImage: "house.slash")
      }
      HStack {
        RobotMapLegend(rooms: run.robotMap.rooms != nil)
        Spacer()
        Text(RobotMapText.alignment(run.robotMap)).font(.callout).foregroundStyle(.secondary)
          .monospacedDigit()
      }
      HStack {
        if let sceneFile, sceneFile.mesh == nil || scan != nil {
          VStack(alignment: .leading, spacing: 3) {
            Text(RobotMapText.orientation(run.robotMap.fit)).monospacedDigit()
            if scan != nil { Text(L.mapIdealLegend) }
          }
          .font(.callout).foregroundStyle(.secondary)
        }
        Spacer()
        Button(L.btnDone) { dismiss() }.keyboardShortcut(.defaultAction)
      }
    }
    .padding(20)
    .frame(minWidth: 1040, idealWidth: 1240, minHeight: 500)
  }
}
