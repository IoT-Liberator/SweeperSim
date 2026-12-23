// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

extension SessionChecks {
  /// No window or renderer. Check the actual SceneKit hierarchy, with
  /// deliberately different travel and opposite angles on the two sides.
  @MainActor static func checkMechanics() throws {
    let commented = #"<sdf xmlns:sim="urn:iot-liberator:sim"><!-- <model name="old"> --><model name="one_brush">"#
      + #"<sim:cleaning_mechanisms><!-- <sim:side_brushes/> --></sim:cleaning_mechanisms></model></sdf>"#
    let facts = RobotRecord.facts(Data(commented.utf8))
    precondition(facts?.name == "one_brush" && facts?.sideBrushes == 1, "a_commented_tag_is_not_a_part: \(String(describing: facts))")
    typealias V = SIMD3<Float>
    let x = V(1, 0, 0), y = V(0, 1, 0), z = V(0, 0, 1)
    func close(_ a: V, _ b: V) {
      precondition(simd_distance(a, b) < 1e-6, "Expected \(b), got \(a)")
    }
    let directory = URL(fileURLWithPath: FileManager.default.currentDirectoryPath).appendingPathComponent("robots")
    // Independent measurements of the shipped SDFs, in metres.
    let models: [(MechanicsModel, Float, Float, Float, Float, Float, Float)] = [
      (.s50, 0.1765, 0.1195, 0.035, 0.144, 0.009, 0.0125),
      (.s6Pure, 0.1765, 0.1195, 0.035, 0.144, 0.009, 0.0125),
      (.mjstg1, 0.175, 0.121, 0.033, 0.118, 0.0085, 0.012),
    ]
    for (model, radius, halfTrack, wheelZ, pivot, trail, rollerZ) in models {
      let laser = model != .mjstg1
      let url = directory.appendingPathComponent(model.file + "/robot.sdf")
      let rig = try MechanicsRig(url: url, dark: !laser)
      let oracle = MechanicsOracle(rig)
      func node(_ name: String) -> SCNNode { rig.root.childNode(withName: name, recursively: true)! }
      precondition(rig.modelID == model && abs(rig.radius - radius) < 1e-6)
      let left = node("wheel_left"), right = node("wheel_right"), roller = node("caster_wheel")
      close(left.simdWorldPosition, V(0, halfTrack, wheelZ))
      close(right.simdWorldPosition, V(0, -halfTrack, wheelZ))
      close(roller.simdWorldPosition, V(pivot - trail, 0, rollerZ))
      precondition(left.parent === node("hub_left") && right.parent === node("hub_right"))
      precondition(roller.parent === node("caster_fork"))
      precondition((rig.scanner != nil) == laser)
      precondition((rig.root.childNode(withName: "lds_cap", recursively: true) != nil) == laser)
      let specification = try BrushModel(url: url)
      let side = node("chassis").childNodes.filter { $0.name == "side_brush" }
      let main = node("main_brush")
      precondition(side.count == specification.sides.count)
      precondition(rig.mainRPM == [1300, 1300, 1350, 1250][Int(model.rawValue) - 1])
      let sideQuarter = 15.0 / rig.sideRPM, mainQuarter = 15.0 / rig.mainRPM
      precondition(oracle.setBrushes((mainQuarter, 0)))
      close(main.simdWorldPosition, V(specification.main!.position))
      close(main.simdOrientation.act(x), -z)
      for hub in side { close(hub.simdOrientation.act(x), x) }
      precondition(oracle.setBrushes((mainQuarter, sideQuarter)))
      close(main.simdOrientation.act(x), -z)
      for (hub, expected) in zip(side, specification.sides) {
        precondition(rig.sideRPM == expected.normalRPM)
        close(hub.simdWorldPosition, V(expected.position))
        close(hub.simdOrientation.act(x), expected.position.y > 0 ? -y : y)
      }
      precondition(!oracle.setBrushes((mainQuarter, sideQuarter)))
      oracle.setBrushes((0, 0))
      close(main.simdOrientation.act(x), x)
      for hub in side { close(hub.simdOrientation.act(x), x) }

      // Bounds in the collision frame include the millimetre-to-metre
      // transform on each skin, whatever its local authoring coordinates.
      let rearBounds = node("fixed_shell").boundingBox
      let frontBounds = node("shell").boundingBox
      precondition(rearBounds.min.x < -CGFloat(radius) * 0.99 && rearBounds.max.x < 1e-5)
      precondition(frontBounds.max.x > CGFloat(radius) * 0.99 && frontBounds.min.x > -1e-5)
      let stage = MechanicsStage(rig: rig, dark: false)
      let dock = stage.scene.rootNode.childNode(withName: "dock_stand", recursively: false)!
      let dockBounds = dock.childNodes[0].boundingBox
      let height = dockBounds.max.z - dockBounds.min.z
      precondition(height > 0.07 && height < 0.13)
      stage.frame(OrbitCamera(), .robot, aspect: 1.6)
      precondition(dock.isHidden)
      stage.frame(OrbitCamera(), .dock, aspect: 1.6)
      precondition(!dock.isHidden && rig.root.parent!.isHidden)
      stage.frame(OrbitCamera(), .pair, aspect: 1.6)
      precondition(!dock.isHidden && !rig.root.parent!.isHidden)
      // Measure the joints in the unshifted robot view. Pair mode translates
      // both stands along the camera's right axis for display.
      stage.frame(OrbitCamera(), .robot, aspect: 1.6)
      let anchored = dock.simdWorldPosition
      let fixed = node("fixed_shell").simdWorldPosition
      let front = node("shell").simdWorldPosition
      var s = PhysicsV1()
      s.run = 1
      s.model = model == .s50 ? MechanicsModel.s6Pure.rawValue : MechanicsModel.s50.rawValue
      s.angleL = .pi / 2
      precondition(!oracle.apply(s, running: true), "A frame from another model was displayed")
      s.model = model.rawValue
      s.flags = laser ? 51 : 32
      s.angleR = -.pi / 2
      s.suspensionL = 0.004
      s.suspensionR = -0.003
      s.swivel = .pi / 2
      s.roller = .pi / 2
      s.bumper = -0.005
      s.cap = -0.001
      s.head = .pi / 2
      let cap = laser ? node("lds_cap").simdWorldPosition : .zero
      precondition(oracle.apply(s, running: true))
      close(left.simdWorldPosition, V(0, halfTrack, wheelZ + 0.004))
      close(right.simdWorldPosition, V(0, -halfTrack, wheelZ - 0.003))
      close(left.simdWorldOrientation.act(x), -z)
      close(right.simdWorldOrientation.act(x), z)
      close(roller.simdWorldPosition, V(pivot, -trail, rollerZ))
      close(roller.simdWorldOrientation.act(z), y)
      close(node("shell").simdWorldPosition, front - x * 0.005)
      close(node("fixed_shell").simdWorldPosition, fixed)
      if let scanner = rig.scanner {
        close(scanner.simdWorldOrientation.act(x), y)
        close(node("lds_cap").simdWorldPosition, cap - z * 0.001)
      }
      precondition(rig.glowing == laser)
      s.sequence += 1
      precondition(!oracle.apply(s, running: true), "A new timestamp alone caused a redraw")
      oracle.apply(s, running: false)
      precondition(!rig.glowing)
      s.roll = 0.1
      s.pitch = 0.2
      oracle.apply(s, running: false)
      close(dock.simdWorldPosition, anchored)
      close(dock.simdWorldOrientation.act(z), z)
      let tilt = simd_quatf(angle: 0.2, axis: y) * simd_quatf(angle: 0.1, axis: x)
      close(left.simdWorldPosition, tilt.act(V(0, halfTrack, wheelZ + 0.004)))
      oracle.apply(PhysicsV1(), running: false)
      close(left.simdWorldPosition, V(0, halfTrack, wheelZ))
      close(roller.simdWorldPosition, V(pivot - trail, 0, rollerZ))
    }
    print("MECHANICS_OK 4 SDFs, 4 docks, 4 main brushes, 5 side brushes, drive, suspension, castor, bumper, cap, scanner, tilt, rest")
  }
}

extension SessionChecks {
  /// Compare the real SceneKit node hierarchy with the portable matrix path.
  /// A paired camera offset must never feed back into a pivot.
  @MainActor static func checkRigSymbol(runtime: URL) throws {
    let directory = URL(fileURLWithPath: FileManager.default.currentDirectoryPath)
      .appendingPathComponent("robots")
    var checked = 0
    var worst: Float = 0
    for model in MechanicsModel.allCases {
      let url = directory.appendingPathComponent(model.file + "/robot.sdf")
      let a = try MechanicsRig(url: url, dark: false)
      let b = try MechanicsRig(url: url, dark: false, library: runtime)
      precondition(!a.usesSharedPose && b.usesSharedPose)
      let oracle = MechanicsOracle(a)
      let first = MechanicsStage(rig: a, dark: false)
      let second = MechanicsStage(rig: b, dark: false)
      func compare(_ old: SCNNode, _ new: SCNNode) {
        let lhs = old.simdWorldTransform, rhs = new.simdWorldTransform
        for column in 0..<4 {
          let error = simd_length(lhs[column] - rhs[column])
          precondition(error < 2e-6, "\(old.name ?? "-") error \(error)")
          worst = max(worst, error)
        }
        checked += 1
        precondition(old.childNodes.count == new.childNodes.count)
        for (c,d) in zip(old.childNodes, new.childNodes) { compare(c,d) }
      }
      var f = PhysicsV1()
      f.abi = 1
      f.model = model.rawValue
      f.flags = model == .mjstg1 ? 32 : 51
      f.run = 1
      f.roll = 0.1
      f.pitch = -0.12
      f.angleL = 1.1
      f.angleR = -0.7
      f.suspensionL = 0.004
      f.suspensionR = -0.003
      f.swivel = -0.35
      f.roller = 0.9
      f.head = 0.4
      f.bumper = -0.005
      f.cap = -0.001
      for subject in [MechanicsSubject.robot, .pair] {
        first.frame(OrbitCamera(), subject, aspect: 1.6)
        second.frame(OrbitCamera(), subject, aspect: 1.6)
        for sample in [nil, f, nil] as [PhysicsV1?] {
          let time = (main: 0.013, side: 0.065)
          oracle.apply(sample ?? PhysicsV1(), running: sample != nil)
          oracle.setBrushes(time)
          _ = b.display(sample, running: sample != nil, time: time)
          precondition(!b.display(sample, running: sample != nil, time: time))
          precondition(a.glowing == b.glowing)
          compare(a.root,b.root)
          compare(first.scene.rootNode.childNode(withName: "dock_stand", recursively: false)!,
                  second.scene.rootNode.childNode(withName: "dock_stand", recursively: false)!)
        }
      }
    }
    // Reload on every switch, as the SwiftUI view does when the model changes.
    let order: [MechanicsModel] = [.s50, .mjstg1, .s6Pure, .s50, .mjstg1, .s50]
    for id in order {
      let rig = try MechanicsRig(url: directory.appendingPathComponent(id.file + "/robot.sdf"),
                                 dark: false, library: runtime)
      precondition(rig.modelID == id)
      let stage = MechanicsStage(rig: rig, dark: false)
      stage.frame(OrbitCamera(), .pair, aspect: 1.6)
      let initial = rig.display(nil, running: false, time: (0, 0))
      let preview = BrushDrive(main: true, side: false)
      precondition(!initial && preview.needsFrames(changed: initial))
      precondition(!BrushDrive.off.needsFrames(changed: initial))
      let quarter = (15 / rig.mainRPM, 0.0)
      precondition(rig.display(nil, running: false, time: quarter))
      let resumed = rig.display(nil, running: false, time: quarter)
      precondition(!resumed && preview.needsFrames(changed: resumed))
      let node = rig.root.childNode(withName: "main_brush", recursively: true)!
      precondition(simd_distance(node.simdOrientation.act(SIMD3<Float>(1,0,0)), SIMD3<Float>(0,0,-1)) < 1e-5)
      var foreign = PhysicsV1()
      foreign.abi = 1
      foreign.model = id == .s50 ? 2 : 1
      foreign.suspensionL = 0.01
      precondition(rig.display(foreign, running: true, time: (0.25, 0.25)))
      precondition(simd_distance(node.simdOrientation.act(SIMD3<Float>(1,0,0)), SIMD3<Float>(1,0,0)) < 1e-5)
    }
    print("RIG_RELOAD_OK seven changes, neutral preview, foreign model reset")
    print("SHARED_RIG_OK 4 models, \(checked) node poses, max column error \(worst)")
  }
}
