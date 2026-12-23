// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
import Foundation

/// Every guide of the robot twin ends where the robot's own SDF puts the part.
func checkDrawnSensorsAreWhereTheSDFPutsThem(_ callouts: [TwinCallout], sdf: URL) throws {
  let document = try XMLDocument(contentsOf: sdf)
  func points(_ path: String) throws -> [CGPoint] {
    try document.nodes(forXPath: "/sdf/model/" + path).map { node in
      let values = (node.stringValue ?? "").split(whereSeparator: \.isWhitespace).compactMap { Double($0) }
      precondition(values.count >= 3, "\(sdf.path): \(path) is not a position")
      return CGPoint(x: values[0], y: values[1])
    }
  }
  let sensor = "link/sensor"
  let cliffs = try points("\(sensor)[starts-with(@name,'cliff_')]/pose")
  let wheels = try points("link[starts-with(@name,'wheel_')]/pose")
  let receivers = try points("*[local-name()='sensors']/*[local-name()='docking_ir_system']"
    + "/*[local-name()='receivers']/*/*[local-name()='position']")
  let radius = Double(try document.nodes(
    forXPath: "/sdf/model/link/collision[@name='shell']/geometry/cylinder/radius").first?.stringValue ?? "")
  var seen = 0
  for callout in callouts {
    let allowed: [CGPoint]
    switch callout.kind {
    case .cliff: allowed = cliffs
      seen += 1
    case .wheel: allowed = wheels
    case .dock: allowed = receivers
    case .imu: allowed = try points("\(sensor)[@name='imu']/pose")
    case .lidar: allowed = try points("\(sensor)[@name='lds']/pose")
    case .wall: allowed = try points("\(sensor)[@name='wall_follow']/pose")
    case .proximity: allowed = try points("\(sensor)[starts-with(@name,'proximity_')]/pose")
    case .bumper:
      precondition(abs(Double(hypot(callout.target.x, callout.target.y)) - (radius ?? .nan)) < 1e-9,
        "\(sdf.path): \(callout.name) is not on the shell of the SDF")
      continue
    }
    precondition(allowed.contains(callout.target),
      "\(sdf.path): \(callout.name) is drawn at \(callout.target.x), \(callout.target.y); the SDF has \(allowed.map { "\($0.x), \($0.y)" })")
  }
  precondition(seen == cliffs.count, "\(sdf.path): \(seen) of \(cliffs.count) floor sensors are drawn")
}

/// `drawn_sensors_are_where_the_sdf_puts_them`, for every robot of the list.
func checkDrawnSensors(runtime: URL) throws {
  let registry = try String(contentsOfFile: "robots/registry.tsv", encoding: .utf8)
    .split(whereSeparator: \.isNewline).filter { !$0.hasPrefix("#") }
  let robots = try RobotCatalog.read(library: runtime)
  precondition(robots.count == registry.count, "the catalog lists \(robots.count) of \(registry.count) robots")
  for (robot, line) in zip(robots, registry) {
    let directory = line.split(separator: "\t")[1]
    try checkDrawnSensorsAreWhereTheSDFPutsThem(
      robot.geometry.callouts(), sdf: URL(fileURLWithPath: "robots/\(directory)/robot.sdf"))
  }
  print("DRAWN_SENSORS_OK drawn_sensors_are_where_the_sdf_puts_them, \(robots.count) robots")
}
