// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

private typealias V = SIMD3<Float>

extension SessionChecks {
  /// No window or renderer. The built-in robots are drawn from their mesh
  /// files, posed by the engine, with deliberately different travel and
  /// opposite angles on the two sides.
  @MainActor static func checkMechanics(runtime: URL) throws {
    let x = V(1, 0, 0), y = V(0, 1, 0), z = V(0, 0, 1)
    func close(_ a: V, _ b: V, _ limit: Float = 1e-5) {
      precondition(simd_distance(a, b) < limit, "Expected \(b), got \(a)")
    }
    // Independent measurements of the shipped SDFs, in metres.
    let models: [(String, Float, Float, Float, Float, Float, Float, [Double])] = [
      ("s50", 0.1765, 0.1195, 0.035, 0.144, 0.009, 0.0125, [1300, 130]),
      ("s6-pure", 0.1765, 0.1195, 0.035, 0.144, 0.009, 0.0125, [1300, 130]),
      ("mjstg1", 0.175, 0.121, 0.033, 0.118, 0.0085, 0.012, [1250, 130]),
    ]
    for (folder, radius, halfTrack, wheelZ, pivot, trail, rollerZ, rpm) in models {
      let laser = folder != "mjstg1"
      let record = RobotRecord.all.first { $0.directory == folder }!
      let mesh = try RobotMesh.read(record.description, library: runtime)
      let rig = try MechanicsRig(mesh: mesh, dark: !laser, library: runtime)
      precondition(abs(rig.radius - radius) < 1e-6 && [rig.mainRPM, rig.sideRPM] == rpm, "\(folder): \(rig.radius) \(rig.mainRPM) \(rig.sideRPM)")
      precondition(rig.station != nil && rig.hasScanner == laser && (rig.bones["Cap"] != nil) == laser)
      precondition(rig.sideBrushes == (folder == "mjstg1" ? 2 : 1))
      precondition((rig.plate != nil) == (folder == "s50"))
      func pivotOf(_ bone: String) -> V {
        let p = mesh.robot.manifest.pivots[bone]!
        return V(p[0], p[1], p[2]) / 1000
      }
      /// Where the engine's pose puts a point of the neutral drawing, metres.
      func moved(_ bone: String, _ point: V) -> V {
        let m = rig.bones[bone]!.simdTransform
        let p = m * SIMD4(point * 1000, 1)
        return V(p.x, p.y, p.z) / 1000
      }
      func turned(_ bone: String, _ direction: V) -> V {
        let p = rig.bones[bone]!.simdTransform * SIMD4(direction, 0)
        return V(p.x, p.y, p.z)
      }
      close(pivotOf("Left"), V(0, halfTrack, wheelZ))
      close(pivotOf("Right"), V(0, -halfTrack, wheelZ))
      close(pivotOf("Roller"), V(pivot - trail, 0, rollerZ))

      let quarter = (main: 15 / rig.mainRPM, side: 15 / rig.sideRPM)
      _ = rig.display(nil, running: false, time: (quarter.main, 0))
      close(turned("Main", x), -z)
      close(turned("SideA", x), x)
      precondition(rig.display(nil, running: false, time: quarter))
      precondition(!rig.display(nil, running: false, time: quarter), "A still robot was redrawn")
      close(turned("SideA", x), pivotOf("SideA").y > 0 ? -y : y)
      close(moved("SideA", pivotOf("SideA")), pivotOf("SideA"))
      _ = rig.display(nil, running: false, time: (0, 0))
      close(turned("Main", x), x)

      var s = PhysicsV1()
      s.abi = 1
      s.run = 1
      s.model = rig.profile + 1
      s.angleL = .pi / 2
      precondition(!rig.display(s, running: true, time: (0, 0)), "A frame from another robot was displayed")
      s.model = rig.profile
      s.flags = laser ? 51 : 32
      s.angleR = -.pi / 2
      s.suspensionL = 0.004
      s.suspensionR = -0.003
      s.swivel = .pi / 2
      s.roller = .pi / 2
      s.bumper = -0.005
      s.cap = -0.001
      s.head = .pi / 2
      precondition(rig.display(s, running: true, time: (0, 0)))
      close(moved("Left", pivotOf("Left")), V(0, halfTrack, wheelZ + 0.004))
      close(moved("Right", pivotOf("Right")), V(0, -halfTrack, wheelZ - 0.003))
      close(turned("Left", x), -z)
      close(turned("Right", x), z)
      close(moved("Roller", pivotOf("Roller")), V(pivot, -trail, rollerZ))
      close(moved("Bumper", .zero), -x * 0.005)
      close(moved("Case", .zero), .zero)
      if laser {
        close(turned("Scanner", x), y)
        close(moved("Cap", .zero), -z * 0.001)
        precondition(rig.glowing && rig.bones["Beam"]?.isHidden == false)
      }
      _ = rig.display(s, running: false, time: (0, 0))
      precondition(!rig.glowing && rig.bones["Beam"]?.isHidden != false)

      let stage = MechanicsStage(robot: rig, dark: false)
      let dock = stage.scene.rootNode.childNode(withName: "dock_stand", recursively: false)!
      let bounds = dock.childNodes[0].boundingBox
      precondition((bounds.max.z - bounds.min.z) > 70 && (bounds.max.z - bounds.min.z) < 130)
      stage.frame(OrbitCamera(), .robot, aspect: 1.6)
      precondition(dock.isHidden)
      stage.frame(OrbitCamera(), .dock, aspect: 1.6)
      precondition(!dock.isHidden && rig.root.parent!.isHidden)
      stage.frame(OrbitCamera(), .pair, aspect: 1.6)
      precondition(!dock.isHidden && !rig.root.parent!.isHidden)
    }
    print("MECHANICS_OK 3 meshes, 3 docks, drive, suspension, castor, bumper, cap, scanner, brushes, rest")
    try checkStationsInView(runtime: runtime)
  }

  /// Every station is in the picture as a whole, whatever its size.
  @MainActor private static func checkStationsInView(runtime: URL) throws {
    var stations = 0
    for record in RobotRecord.all {
      let mesh = try RobotMesh.read(record.description, library: runtime)
      let rig = try MechanicsRig(mesh: mesh, dark: false, library: runtime)
      guard let station = rig.station else { continue }
      stations += 1
      let stage = MechanicsStage(robot: rig, dark: false)
      let (low, high) = station.boundingBox
      for subject in [MechanicsSubject.pair, .dock] {
        for camera in [OrbitCamera(), .overhead(subject, underside: false), .overhead(subject, underside: true)] {
          for aspect in [1.0, 1.6, 2.2] {
            stage.frame(camera, subject, aspect: aspect)
            let half = tan(Double(stage.lens.camera!.fieldOfView) * .pi / 360)
            for corner in 0..<8 {
              let at = V(Float(corner & 1 == 0 ? low.x : high.x), Float(corner & 2 == 0 ? low.y : high.y),
                Float(corner & 4 == 0 ? low.z : high.z))
              let world = station.simdConvertPosition(at, to: nil)
              let seen = stage.lens.simdTransform.inverse * SIMD4(world, 1)
              precondition(Double(abs(seen.y / seen.z)) <= half && Double(abs(seen.x / seen.z)) <= half * aspect,
                "\(record.directory): the station leaves the picture, \(subject), aspect \(aspect), at \(at)")
            }
          }
        }
      }
    }
    precondition(stations == RobotRecord.all.count)
    print("STATIONS_OK \(stations) stations whole in every standard view")
  }

  /// A robot of the user's own is drawn as itself: from the collision shapes of
  /// its description, where no mesh files lie beside it.
  @MainActor static func checkRobotNobodyNamed(runtime: URL) throws {
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(at: folder) }
    let text = try String(contentsOf: RobotRecord.first.description, encoding: .utf8)
      .replacingOccurrences(of: "<model name=\"roborock_s50\">", with: "<model name=\"nobody\">")
      .replacingOccurrences(of: "<radius>0.1765</radius>", with: "<radius>0.19</radius>")
    let file = folder.appendingPathComponent("nobody.sdf")
    try Data(text.utf8).write(to: file)
    let choice = RobotChoice.resolve(file.path)
    precondition(choice.description.path == file.path, "drawn from \(choice.description.path)")
    let rig = try MechanicsRig(mesh: RobotMesh.read(choice.description, library: runtime), dark: false, library: runtime)
    precondition(abs(rig.radius - 0.19) < 1e-6 && rig.station == nil, "drawn with radius \(rig.radius)")
    var reach: CGFloat = 0
    rig.bones["Bumper"]!.enumerateChildNodes { node, _ in reach = max(reach, node.boundingBox.max.x) }
    precondition(abs(reach - 190.3) < 1, "the bumper reaches \(reach) mm")

    // Without mesh files the K10+'s scanner, bumper and wheels are told apart by colour.
    let other = folder.appendingPathComponent("k10.sdf")
    try FileManager.default.copyItem(at: URL(fileURLWithPath: "robots/k10-plus/robot.sdf"), to: other)
    let mesh = try RobotMesh.read(other, library: runtime)
    let manifest = mesh.robot.manifest
    func colours(_ bone: String) -> Set<[Float]> {
      Set(manifest.parts.filter { $0.bone == bone }.map { manifest.materials[$0.material].color })
    }
    let told = [colours("Scanner"), colours("Bumper"), colours("Left"), colours("Case")]
    precondition(told.allSatisfy { !$0.isEmpty })
    for i in told.indices { for j in told.indices where i < j { precondition(told[i] != told[j]) } }
    precondition(mesh.station == nil && manifest.pivots["SideA"] != nil && manifest.pivots["SideB"] == nil)
    print("ROBOT_NOBODY_NAMED_OK own description drawn from its shapes, K10+ told apart by colour")
  }

  /// The K10+ is drawn with what is fitted: its bin from the start, its cloth
  /// once a hand puts it on.
  @MainActor static func checkRemovableParts(runtime: URL) throws {
    let record = RobotRecord.all.first { $0.directory == "k10-plus" }!
    let mesh = try RobotMesh.read(record.description, library: runtime)
    precondition(mesh.fittedAtStart == ["bin"], "\(mesh.fittedAtStart)")
    let rig = try MechanicsRig(mesh: mesh, dark: false, library: runtime)
    let parts = mesh.robot.manifest.parts
    let bin = parts.filter { $0.with == "bin" }.count, cloth = parts.filter { $0.with == "cloth" }.count
    let bare = parts.filter { $0.without == "cloth" }.count
    precondition(bin > 0 && cloth > 0 && bare > 0)
    func hidden() -> Int { rig.root.childNodes { node, _ in node.geometry != nil && node.isHidden }.count }
    precondition(hidden() == cloth, "as a run starts: \(hidden())")
    precondition(!rig.fit([:]), "nothing changed, yet redrawn")
    precondition(rig.fit(["cloth": true, "bin": false]))
    precondition(hidden() == bin + bare, "cloth on, bin off: \(hidden())")
    precondition(rig.fit([:]) && hidden() == cloth, "as a run starts again")
    print("REMOVABLE_PARTS_OK bin and cloth drawn while fitted")
  }

  /// A mesh of the user's own that breaks a rule costs its files, not the
  /// robot: it is drawn from its collision shapes, and the app is told why.
  @MainActor static func checkBrokenMesh(runtime: URL) throws {
    let folder = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at: folder, withIntermediateDirectories: true)
    defer { try? FileManager.default.removeItem(at: folder) }
    let file = folder.appendingPathComponent("robot.sdf")
    try FileManager.default.copyItem(at: RobotRecord.first.description, to: file)
    try FileManager.default.copyItem(at: URL(fileURLWithPath: "examples/box-robot/robot"),
      to: folder.appendingPathComponent("robot"))
    let manifest = folder.appendingPathComponent("robot/scene.json")
    let sound = try String(contentsOf: manifest, encoding: .utf8)
    let example = try RobotMesh.read(file, library: runtime)
    precondition(example.fault == nil && example.robot.manifest.parts.count == 4, example.fault ?? "")
    let broken = [
      ("plate", "\"version\": 1,", "\"version\": 1, \"plate\": {\"center\": [0, 0], \"size\": [1]},"),
      ("pivot", "\"Case\": [0, 0, 0]", "\"Case\": [0, 0, 0], \"SideA\": [0]"),
      ("span", "\"firstIndex\": 36,", "\"firstIndex\": 9223372036854775807,"),
      ("backdrop", "\"version\": 1,", "\"version\": 1, \"backdrop\": [[1e30, 0, 0], [0, 0, 0], [0, 0, 0]],"),
    ]
    for (name, sane, wrong) in broken {
      precondition(sound.contains(sane), name)
      try Data(sound.replacingOccurrences(of: sane, with: wrong).utf8).write(to: manifest)
      let mesh = try RobotMesh.read(file, library: runtime)
      let rig = try MechanicsRig(mesh: mesh, dark: true, library: runtime)
      _ = MechanicsStage(robot: rig, dark: true)
      precondition(rig.station == nil && rig.bones["Scanner"] != nil, "\(name): not drawn from its shapes")
      precondition(mesh.fault?.contains("scene.json") == true, "\(name): \(mesh.fault ?? "nothing said")")
    }
    print("BROKEN_MESH_OK drawn from shapes, each file named")
  }
}
