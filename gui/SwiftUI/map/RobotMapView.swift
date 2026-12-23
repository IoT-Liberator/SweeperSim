// SPDX-License-Identifier: Apache-2.0
import SwiftUI

// The robot's own map (SLAM): pictures of its grid, the map in its own frame,
// its walls and path laid over the house, and the three-pane comparison.
// The model is `RobotMapModel` in LinuxPanel.swift.

enum RobotMapText {
  static let robotMap = String(localized: "Robot map")
  static let slam = String(localized: "SLAM")
  static let noMap = String(localized: "No map yet")
  static let waiting = String(localized: "Waiting for the robot's map…")
  static let none = String(localized: "The robot's application has not created its map yet")
  static let empty = String(localized: "Nothing mapped yet")
  static let compare = String(localized: "Compare with the house")
  static let comparison = String(localized: "Robot map and the house")
  static let housePane = String(localized: "House and true path")
  static let mapPane = String(localized: "Robot map and believed path")
  static let overlayPane = String(localized: "Robot map over the house")
  static let truePath = String(localized: "True path")
  static let believedPath = String(localized: "Believed path")
  static let rooms = String(localized: "Robot's rooms")
  static let walls = String(localized: "Robot's walls")
  static let freeSpace = String(localized: "Robot's free space")
  static let done = String(localized: "Done")
  static let cutting = String(localized: "Generating ideal scan…")
  static let unavailable = String(localized: "Ideal scan unavailable. Check the scene mesh and robot model.")
  static let ideal = String(
    localized: "Ideal scan · 5 cm cells · Free means floor at the cell centre with no obstacle in the scanner band.")

  static func orientation(_ fit: RobotMapFit?) -> String {
    guard let fit else { return String(localized: "Middle map in its original orientation until aligned") }
    return String(format: String(localized: "Middle map shown turned by %.1f°"), fit.rotation * 180 / .pi)
  }
  static let noScene = String(localized: "No scene loaded")
  static let overlayTip = String(
    localized: "The robot's walls and believed path over the house, aligned by a least-squares fit of its believed poses to the true ones.")
  static let pathIncomplete = String(localized: "path incomplete")

  static func unreadable(_ reason: String) -> String {
    let why =
      switch reason {
      case "kernel": String(localized: "unrecognised Linux kernel")
      case "ambiguous": String(localized: "more than one map found")
      case "busy": String(localized: "the map is being written")
      case "swapped": String(localized: "the map is swapped out")
      case "corrupt": String(localized: "inconsistent kernel data")
      case "size": String(localized: "unexpected map size")
      default: reason
      }
    return String(localized: "The map cannot be read right now (\(why))")
  }

  /// What the map's state is, in words; nil when there is a map to show.
  static func state(_ map: RobotMapModel, running: Bool) -> String? {
    switch map.status {
    case nil: return running ? waiting : noMap
    case .none?: return none
    case .empty?: return map.grid == nil ? empty : nil
    case .unreadable(let reason)?: return map.grid == nil ? unreadable(reason) : nil
    case .ok?: return map.grid == nil ? waiting : nil
    }
  }

  /// The line under the map: its size and age, or why there is none.
  static func line(_ map: RobotMapModel, running: Bool) -> String {
    if let state = state(map, running: running) { return state }
    var parts = [String]()
    if let grid = map.grid {
      parts.append(String(localized: "\(grid.walls) wall cells"))
    }
    if let rooms = map.rooms { parts.append(String(localized: "\(rooms.labels.count) rooms")) }
    parts.append(String(localized: "path \(map.path.count) points"))
    if map.pathGap { parts.append(pathIncomplete) }
    if case .unreadable(let reason)? = map.status { parts.append(unreadable(reason)) }
    if let t = map.time { parts.append("T+ \(formatClock(t))") }
    return parts.joined(separator: " · ")
  }

  /// How well the robot's map lines up with the house, or why it does not yet.
  static func alignment(_ map: RobotMapModel) -> String {
    if let fit = map.fit {
      return String(
        format: String(
          localized: "Aligned from %d poses · residual %.1f cm RMS, %.1f cm largest · rotation %.1f°"),
        fit.pairs, fit.rms * 100, fit.peak * 100, fit.rotation * 180 / .pi)
    }
    if map.pairCount < RobotMapModel.minimumPairs {
      return String(
        localized: "Not aligned yet: \(map.pairCount) of \(RobotMapModel.minimumPairs) poses")
    }
    return String(localized: "Not aligned yet: the robot has not moved far enough")
  }

  /// The map for a screen reader.
  static func description(_ map: RobotMapModel, running: Bool) -> String {
    guard let grid = map.grid else { return "\(robotMap): \(line(map, running: running))" }
    let w = Double(grid.width) * RobotMapGrid.cellMM / 1000
    let h = Double(grid.height) * RobotMapGrid.cellMM / 1000
    var text = String(
      format: String(localized: "%@: %.1f by %.1f m mapped, %d wall cells, path of %d points"),
      robotMap, w, h, grid.walls, map.path.count)
    if let rooms = map.rooms { text += ", " + String(localized: "\(rooms.labels.count) rooms") }
    if let pose = map.pose, pose.valid {
      text += String(
        format: String(localized: ", believed position X %.2f m, Y %.2f m in its own frame"),
        pose.x / 1000, pose.y / 1000)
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
  /// Opacity of the tint over the house and in the 3D map layer.
  static let overHouse = 0.55, inScene = 0.45
}

/// The colours: the house and the robot's grid in the scene's style, what
/// the robot believes (its walls over the house, its path and pose) in the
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
  /// The house when the robot's map lies over it: walls receded.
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

/// What is really behind the drawings the scene lays over the house: the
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
    /// Walls, free and unknown cells as the scene draws a house.
    case own
    /// Walls and a light wash over free cells.
    case wallsAndFree
  }

  private struct MapKey: Hashable {
    let revision, rooms: Int
    let style: Style
    let dark: Bool
  }
  private struct HouseKey: Hashable {
    /// Even a reload at the same path can change the mesh.
    let scene: UUID
    let dark, muted: Bool
  }
  private var maps = [MapKey: CGImage]()
  private var houses = [HouseKey: CGImage]()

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

  func house(_ plan: FloorPlan, scan: IdealScan?, palette: RobotMapPalette, muted: Bool = false) -> CGImage? {
    guard plan.mesh == nil || scan != nil else { return nil }
    let key = HouseKey(scene: plan.comparison.id, dark: palette.dark, muted: muted)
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
      let cells = Array(plan.grid.utf8)
      let rooms = t.rooms.map { rgba($0) }
      let floor = rgba(t.defaultRoom)
      image = raster(width: plan.width, height: plan.height) { i in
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

  /// The robot's cells over the house, then the true path, then the believed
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

/// The comparison the inset opens: the house with the true path, the robot's
/// own map with its believed path, and the robot's map laid over the house,
/// all at one scale. A view of values, so that it can be drawn off screen.
struct RobotMapComparisonPanes: View {
  let map: RobotMapModel
  let plan: FloorPlan
  let scan: IdealScan?
  /// The true path and pose, scene metres.
  let trail: [CGPoint]
  let truePose: SIMD3<Double>?
  @Environment(\.colorScheme) private var scheme

  var body: some View {
    let palette = RobotMapPalette(scheme)
    let pictures = RobotMapPictures.shared
    let house = pictures.house(plan, scan: scan, palette: palette)
    let receded = pictures.house(plan, scan: scan, palette: palette, muted: true)
    let own = pictures.map(map, style: .own, palette: palette)
    let laid = pictures.map(map, style: .wallsAndFree, palette: palette)
    let metres = SIMD2(Double(plan.width), Double(plan.height)) * plan.cell
    let truePath = trail.map { SIMD2(Double($0.x), Double($0.y)) }
    HStack(alignment: .top, spacing: 12) {
      pane(RobotMapText.housePane) { context, size in
        let scene = sceneTransform(metres, size)
        if let house { RobotMapDrawing.cells(house, cellTransform.concatenating(scene), in: context) }
        RobotMapDrawing.line(truePath, scene, color: palette.trailColor, width: 2, in: context)
        if let truePose {
          RobotMapDrawing.marker(
            at: SIMD2(truePose.x, truePose.y), yaw: truePose.z, reach: 0.1, scene,
            color: palette.trailColor, size: 6, in: context)
        }
      }
      pane(RobotMapText.mapPane) { context, size in
        context.fill(Path(CGRect(origin: .zero, size: size)), with: .color(palette.color(palette.theme.void)))
        guard let box = RobotMapDrawing.bounds(map) else { return }
        // The scale of the house panes, so that the three compare.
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
      pane(RobotMapText.overlayPane) { context, size in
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

  /// A cell of the house in scene metres.
  private var cellTransform: CGAffineTransform {
    let cell = scan?.cell ?? plan.cell
    return CGAffineTransform(scaleX: cell, y: cell)
  }

  /// Scene metres to points: the whole house centred, y up.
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
        .aspectRatio(CGFloat(plan.width) / CGFloat(plan.height), contentMode: .fit)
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
      entry(RobotMapText.truePath) {
        Capsule().fill(palette.trailColor).frame(width: 22, height: 3)
      }
      entry(RobotMapText.believedPath) {
        Capsule().fill(palette.believedColor).frame(width: 22, height: 1.5)
      }
      entry(RobotMapText.walls) {
        Rectangle().fill(palette.believedColor).frame(width: 8, height: 8)
      }
      entry(RobotMapText.freeSpace) {
        Rectangle().fill(palette.believedColor.opacity(0.22)).frame(width: 14, height: 10)
      }
      if rooms {
        entry(RobotMapText.rooms) {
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
  let plan: FloorPlan?
  @State private var scan: IdealScan?
  @State private var failed = false
  @Environment(\.dismiss) private var dismiss

  var body: some View {
    VStack(alignment: .leading, spacing: 12) {
      HStack(alignment: .firstTextBaseline) {
        Text(RobotMapText.comparison).font(.title2.weight(.semibold))
        Text(RobotMapText.slam).font(.caption2.weight(.bold))
          .padding(.horizontal, 5).padding(.vertical, 1)
          .overlay(Capsule().strokeBorder(Color.secondary))
        Spacer()
        Text(RobotMapText.line(run.robotMap, running: run.running))
          .font(.callout).foregroundStyle(.secondary).monospacedDigit()
      }
      if let plan {
        if plan.mesh == nil || scan != nil {
          RobotMapComparisonPanes(
            map: run.robotMap, plan: plan, scan: scan, trail: run.poseTrail,
            truePose: run.livePose.map { SIMD3($0.x, $0.y, $0.yaw) })
        } else if failed {
          ContentUnavailableView(RobotMapText.unavailable, systemImage: "house.slash")
        } else {
          ProgressView(RobotMapText.cutting).frame(maxWidth: .infinity, maxHeight: .infinity)
            .task {
              let height = (try? RobotCatalog.geometry(of: run.modelName).get())?.lidar?.position[2]
              do { scan = try await plan.comparison.load(plan: plan, scannerHeight: height) }
              catch { failed = true }
            }
        }
      } else {
        ContentUnavailableView(RobotMapText.noScene, systemImage: "house.slash")
      }
      HStack {
        RobotMapLegend(rooms: run.robotMap.rooms != nil)
        Spacer()
        Text(RobotMapText.alignment(run.robotMap)).font(.callout).foregroundStyle(.secondary)
          .monospacedDigit()
      }
      HStack {
        if let plan, plan.mesh == nil || scan != nil {
          VStack(alignment: .leading, spacing: 3) {
            Text(RobotMapText.orientation(run.robotMap.fit)).monospacedDigit()
            if scan != nil { Text(RobotMapText.ideal) }
          }
          .font(.callout).foregroundStyle(.secondary)
        }
        Spacer()
        Button(RobotMapText.done) { dismiss() }.keyboardShortcut(.defaultAction)
      }
    }
    .padding(20)
    .frame(minWidth: 1040, idealWidth: 1240, minHeight: 500)
  }
}
