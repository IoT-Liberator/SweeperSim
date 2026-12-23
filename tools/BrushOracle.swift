// SPDX-License-Identifier: Apache-2.0
// Test-only projection used to compare rasterized traces with the reference.
import Foundation
import simd

extension BrushDrive {
  static func estimate(cleanRequested: Bool, wheels: PhysicsV1) -> Self {
    // imu::DRIVE_TURNING, metres/second at the rim. Includes turns in place.
    let turning = max(abs(wheels.rimL), abs(wheels.rimR)) > 0.001
    return cleanRequested && turning ? Self(main: true, side: true) : .off
  }
}

/// Cross-sections and reference tip arcs, in world metres. Keep the two
/// ends of the roller in order even when they travel in opposite directions.
struct BrushPath {
  typealias Point = SIMD3<Double>
  enum Mark {
    case band(Point, Point, Point, Point)
    case stroke(Point, Point)
  }

  private struct Pose {
    let origin, forward, left: Point
    init(_ a: TruthV1, _ b: TruthV1, _ f: Double) {
      func mix(_ x: Double, _ y: Double) -> Double { x + (y - x) * f }
      let yaw = mix(a.yaw, b.yaw), roll = mix(a.roll, b.roll), pitch = mix(a.pitch, b.pitch)
      let x = Point(cos(yaw), sin(yaw), 0), y = Point(-x.y, x.x, 0), z = Point(0, 0, 1)
      origin = Point(mix(a.x, b.x), mix(a.y, b.y), mix(a.floorZ + a.z, b.floorZ + b.z))
      forward = x * cos(pitch) - z * sin(pitch)
      left = y * cos(roll) + (x * sin(pitch) + z * cos(pitch)) * sin(roll)
    }

    // SDF z is the height of the axle/hub. Its footprint is on the
    // chassis's local z=0 plane (physics::Body), not at the hub height.
    func floor(_ p: Point) -> Point { origin + forward * p.x + left * p.y }

    func roller(_ brush: BrushModel.Main) -> (Point, Point) {
      let centre = floor(brush.position), half = left * (brush.width / 2)
      return (centre - half, centre + half)
    }

    func tip(_ brush: BrushModel.Side, _ angle: Double) -> Point {
      floor(brush.position) + (forward * cos(angle) + left * sin(angle)) * brush.radius
    }
  }

  private var previous: TruthV1?
  private var drive = BrushDrive.off
  private var elapsed = (main: 0.0, side: 0.0)

  /// Project the floor trace's motor-on clock to the latest display sample.
  /// A completed span is counted by append, never by the render loop.
  func brushTimes(at frame: PhysicsV1) -> (main: Double, side: Double) {
    guard let previous, frame.run == previous.run, frame.epoch == previous.epoch,
      frame.ticks > previous.ticks else { return elapsed }
    let next = BrushDrive.estimate(cleanRequested: true, wheels: frame)
    let dt = Double(frame.ticks - previous.ticks) / 72_000_000
    return (elapsed.main + (drive.main && next.main ? dt : 0),
            elapsed.side + (drive.side && next.side ? dt : 0))
  }

  mutating func interrupt() {
    previous = nil
    drive = .off
  }

  mutating func append(
    _ b: TruthV1, drive next: BrushDrive, model: BrushModel, emit: (Mark) -> Void
  ) {
    guard let a = previous, a.run == b.run, a.epoch == b.epoch else {
      previous = b
      drive = next
      return
    }
    guard b.ticks > a.ticks else { return }
    defer { previous = b; drive = next }
    let seconds = Double(b.ticks - a.ticks) / 72_000_000
    // Never draw a shortcut after a stall, world jump or missing history.
    guard seconds <= 0.25, hypot(b.x - a.x, b.y - a.y) < PoseGlide.jump else { return }
    let main = drive.main && next.main ? model.main : nil
    let side = drive.side && next.side
    guard main != nil || side else { return }
    let turn = abs(b.yaw - a.yaw)
    let rpm = side ? model.sides.compactMap(\.normalRPM).max() ?? 0 : 0
    // At most ten degrees per chord, accounting for hub and body rotation.
    let steps = Int(min(128, max(1, ceil((turn + seconds * rpm * .pi / 30) / (.pi / 18)))))
    var from = Pose(a, b, 0)
    for i in 1...steps {
      let f = Double(i) / Double(steps)
      let to = Pose(a, b, f)
      if let main {
        let (r0, l0) = from.roller(main), (r1, l1) = to.roller(main)
        emit(.band(r0, l0, l1, r1))
      }
      if side {
        for brush in model.sides {
          guard let rpm = brush.normalRPM else { continue }
          // Match the Mechanics convention. At +X both hubs sweep
          // towards the centreline. There is no shaft encoder in the SDF.
          let rate = (brush.position.y > 0 ? -rpm : rpm) * .pi / 30
          let start = elapsed.side + seconds * Double(i - 1) / Double(steps)
          emit(.stroke(from.tip(brush, rate * start), to.tip(brush, rate * (elapsed.side + seconds * f))))
        }
      }
      from = to
    }
    if main != nil { elapsed.main += seconds }
    if side { elapsed.side += seconds }
  }
}


/// Cleaning geometry in the SDF model frame, in metres (+X forward, +Y left).
/// The bundled SDFs specify sweep radii and nominal speeds, but no arm counts,
/// rotation directions or initial phases.
struct BrushModel: Equatable, Sendable {
  struct Main: Equatable, Sendable {
    let position: SIMD3<Double>
    let width: Double
  }

  struct Side: Equatable, Sendable {
    let position: SIMD3<Double>
    let radius: Double
    let normalRPM, wallRPM: Double?
  }

  let main: Main?
  let sides: [Side]
}

extension BrushModel {
  init(url: URL) throws {
    let document = try XMLDocument(contentsOf: url, options: .nodeLoadExternalEntitiesNever)
    guard let model = document.rootElement()?.elements(forName: "model").first,
      let tools = model.elements(forName: "sim:cleaning_mechanisms").first
    else { throw CocoaError(.fileReadCorruptFile) }

    func field(_ element: XMLElement, _ tag: String) -> String? {
      element.elements(forName: "sim:" + tag).first?.stringValue?.trimmingCharacters(in: .whitespacesAndNewlines)
    }
    func positive(_ element: XMLElement, _ tag: String) -> Double? {
      guard let text = field(element, tag), let value = Double(text), value.isFinite, value > 0 else { return nil }
      return value
    }
    func position(_ element: XMLElement, _ tag: String) -> SIMD3<Double>? {
      guard let parts = field(element, tag)?.split(whereSeparator: \.isWhitespace), parts.count == 3 else { return nil }
      let xyz = parts.compactMap { Double($0) }
      guard xyz.count == 3, xyz.allSatisfy(\.isFinite) else { return nil }
      return SIMD3(xyz)
    }

    // An attached wipe plate can cover the main brush.
    let covered = tools.elements(forName: "sim:mop_module").contains { mop in
      field(mop, "attached") == "true" && field(mop, "disables_main_brush") == "true"
    }
    if !covered, let brush = tools.elements(forName: "sim:main_brush").first,
      let p = position(brush, "position"), let width = positive(brush, "width")
    {
      main = Main(position: p, width: width)
    } else {
      main = nil
    }

    var hubs = [Side]()
    for brush in tools.elements(forName: "sim:side_brush") + tools.elements(forName: "sim:side_brushes") {
      guard let r = positive(brush, "sweep_radius") else { continue }
      for key in ["position", "left_position", "right_position"] {
        guard let p = position(brush, key) else { continue }
        hubs.append(Side(position: p, radius: r,
          normalRPM: positive(brush, "rpm_normal"), wallRPM: positive(brush, "rpm_wall_follow")))
      }
    }
    sides = hubs
  }
}
