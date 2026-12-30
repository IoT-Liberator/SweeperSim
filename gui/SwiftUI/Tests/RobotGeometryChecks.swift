// SPDX-License-Identifier: Apache-2.0
import CoreGraphics
import SceneKit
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
    switch callout.part.prefix { !$0.isNumber } {
    case "cliff": allowed = cliffs
      seen += 1
    case "wheel": allowed = wheels
    case "dock": allowed = receivers
    case "imu": allowed = try points("\(sensor)[@name='imu']/pose")
    case "lidar": allowed = try points("\(sensor)[@name='lds']/pose")
    case "wall": allowed = try points("\(sensor)[@name='wall_follow']/pose")
    case "proximity": allowed = try points("\(sensor)[starts-with(@name,'proximity_')]/pose")
    default:
      precondition(callout.part == "bumper", callout.part)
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
      robot.geometry.callouts ?? [], sdf: URL(fileURLWithPath: "robots/\(directory)/robot.sdf"))
  }
  print("DRAWN_SENSORS_OK drawn_sensors_are_where_the_sdf_puts_them, \(robots.count) robots")
}

/// A description of the user's own: read off the drawing thread and drawn as
/// it was read before each session, its shell where a moved axle puts it, a
/// commented-out part left out.
@MainActor func checkEditedRobot(runtime: URL) async throws {
  let file = FileManager.default.temporaryDirectory.appendingPathComponent("edited-\(UUID().uuidString).sdf")
  defer { try? FileManager.default.removeItem(at: file) }
  let original = try String(contentsOfFile: "robots/s50/robot.sdf", encoding: .utf8)
  try Data(original.utf8).write(to: file)
  let run = RobotRun(bundled: BundledImages(firmware: nil, linuxRoot: nil, frameworks: nil))
  var setup = run.setup
  setup.robot = RobotChoice.resolve(file.path)
  run.apply(setup)
  precondition(try! run.geometry.get().radius == 0.1765)

  // A session takes what was read and does not go to the file itself.
  let refused = SessionRequest(kind: .bench, robot: file.path, scene: file, slots: [:])
  try FileManager.default.removeItem(at: file)
  run.launch(refused, library: runtime, recordings: file.deletingLastPathComponent())
  precondition((try? run.geometry.get()) != nil, "a session read the description where it draws")
  run.stop()

  var edited = original.replacingOccurrences(of: "<radius>0.1765</radius>", with: "<radius>0.18</radius>")
  for side in ["0.1195", "-0.1195"] {
    edited = edited.replacingOccurrences(of: "<pose>0 \(side) 0.035", with: "<pose>0.015 \(side) 0.035")
  }
  edited = edited.replacingOccurrences(of: "<sim:main_brush>", with: "<!-- <sim:side_brushes/> --><sim:main_brush>")
  try Data(edited.utf8).write(to: file)
  await run.rereadOwnRobot()
  run.launch(refused, library: runtime, recordings: file.deletingLastPathComponent())
  let robot = try run.geometry.get()
  precondition(robot.radius == 0.18, "an edited robot is still drawn with radius \(robot.radius)")
  precondition(robot.sideBrushes.count == 1, "a commented-out side brush counts")

  // Heading +y: the axle is 15 mm ahead of the shell's centre.
  let centre = robot.shellCentre(x: 1, y: 2, yaw: .pi / 2)
  precondition(abs(centre.x - 1) < 1e-9 && abs(centre.y - 1.985) < 1e-9, "shell at \(centre)")
  let marker = sceneRobot(robot)
  precondition(abs(Double(marker.childNodes[0].simdPosition.x) + 0.015) < 1e-6,
    "the house robot's shell is not behind its axle")
  print("EDITED_ROBOT_OK read again, shell by the axle, commented brush left out")
}

/// No guide line or sensor ray runs through the word FRONT, and the word of a
/// closed bumper stays clear of it.
@MainActor func checkFrontWordIsClear(runtime: URL) throws {
  for robot in try RobotCatalog.read(library: runtime) {
    let twin = RobotTwin(robot: robot.geometry, reading: { _ in .none }, bumperContact: nil)
    let (word, lines) = twin.front(in: CGSize(width: 420, height: twin.height))
    for (a, b) in lines {
      for i in 0...400 {
        let t = Double(i) / 400
        let point = CGPoint(x: a.x + (b.x - a.x) * t, y: a.y + (b.y - a.y) * t)
        precondition(!word.contains(point), "\(robot.name): a line crosses FRONT at \(point.x), \(point.y)")
      }
    }
    precondition(word.minY >= 0, "\(robot.name): FRONT is outside the drawing")
    let contact = twin.contact(in: CGSize(width: 420, height: twin.height))
    precondition(!contact.intersects(word), "\(robot.name): \(contact) runs into FRONT at \(word)")
  }
  print("FRONT_WORD_OK clear of guides and rays")
}
