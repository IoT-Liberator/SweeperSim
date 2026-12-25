// SPDX-License-Identifier: Apache-2.0
// Old and new drawings side by side, with the same camera and light.
import AppKit
import SceneKit
import simd

extension DrawnRig {
  /// What the stage shows of a drawn robot.
  var staged: StagedRobot {
    StagedRobot(root: root, station: station(), radius: radius, centre: centre,
      aside: modelID == .mjstg1 ? 0 : -0.009,
      backdrop: modelID == .s6Pure ? [0x9ca9b9, 0x637387, 0x2b394e].map { rgb in
        [16, 8, 0].map { Float(rgb >> $0 & 255) / 255 }
      } : nil,
      plate: modelID == .s50 ? S50Underside.plateCentre : nil)
  }
}

private let half = CGSize(width: 800, height: 600)

@MainActor private func picture(_ scene: SCNScene, _ camera: SCNNode) -> NSImage {
  let renderer = SCNRenderer(device: nil, options: nil)
  renderer.scene = scene
  renderer.pointOfView = camera
  SCNTransaction.flush()
  return renderer.snapshot(atTime: 0, with: half, antialiasingMode: .multisampling4X)
}

/// Writes `old` and `new` side by side, 1600 pixels wide.
@MainActor private func pair(_ old: NSImage?, _ new: NSImage, _ name: String, _ folder: URL) throws {
  let width = old == nil ? 800 : 1600
  guard let bitmap = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: width, pixelsHigh: 600,
    bitsPerSample: 8, samplesPerPixel: 4, hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB,
    bytesPerRow: 0, bitsPerPixel: 0), let context = NSGraphicsContext(bitmapImageRep: bitmap)
  else { throw CocoaError(.fileWriteUnknown) }
  NSGraphicsContext.saveGraphicsState()
  NSGraphicsContext.current = context
  var x = 0.0
  for (image, title) in [(old, "old"), (new, "new")] {
    guard let image else { continue }
    image.draw(in: NSRect(x: x, y: 0, width: 800, height: 600))
    (title as NSString).draw(at: NSPoint(x: x + 10, y: 8), withAttributes: [
      .font: NSFont.boldSystemFont(ofSize: 18), .foregroundColor: NSColor.systemRed])
    x += 800
  }
  NSColor.systemRed.setFill()
  if old != nil { NSRect(x: 799, y: 0, width: 2, height: 600).fill() }
  NSGraphicsContext.restoreGraphicsState()
  guard let png = bitmap.representation(using: .png, properties: [:]) else { throw CocoaError(.fileWriteUnknown) }
  try png.write(to: folder.appendingPathComponent(name + ".png"))
}

/// A step with every joint away from rest.
private func moved(_ profile: UInt32, laser: Bool) -> PhysicsV1 {
  var s = PhysicsV1()
  s.abi = 1
  s.run = 1
  s.model = profile
  s.flags = laser ? 51 : 32
  s.roll = 0.05
  s.pitch = -0.06
  s.angleL = 1.1
  s.angleR = -0.7
  s.suspensionL = 0.004
  s.suspensionR = -0.006
  s.swivel = 1.1
  s.roller = 0.9
  s.bumper = -0.005
  s.cap = -0.002
  s.head = 0.9
  return s
}

private let views: [(String, OrbitCamera, MechanicsSubject)] = [
  ("top", .overhead(.pair, underside: false), .pair),
  ("open", OrbitCamera(), .pair),
  ("underneath", .overhead(.pair, underside: true), .pair),
  ("robot-underneath", .overhead(.robot, underside: true), .robot),
  ("dock", OrbitCamera(), .dock),
]

@MainActor private func stagePicture(_ robot: StagedRobot, _ camera: OrbitCamera, _ subject: MechanicsSubject,
                                     dark: Bool = false) -> NSImage {
  let stage = MechanicsStage(robot: robot, dark: dark)
  stage.frame(camera, subject, aspect: half.width / half.height)
  return picture(stage.scene, stage.lens)
}

/// The house as the app shows it, the robot where the scene starts, close up.
@MainActor private func housePicture(_ geometry: RobotGeometry, iso: Bool, _ robot: (SCNNode, SCNNode) -> Void) throws -> NSImage {
  let file = try SceneFile.read(from: URL(fileURLWithPath: "scenes/room.json"))
  let pose = file.start
  let camera = SceneProjection(sceneFile: file, size: half, pose: pose, quarter: 0, overhead: !iso,
    zoom: 6, pan: .zero, follow: true)
  let view = SceneViewport(sceneFile: file, camera: camera, pose: pose, history: ScanHistory(), emitted: 0,
    showRays: false, showHits: false, showTrail: false, geometry: geometry)
  let renderer = MapRenderer(sceneFile: file, theme: .day, geometry: geometry, robot: nil)
  renderer.frame = NSRect(origin: .zero, size: half)
  renderer.drawFrame(view)
  guard let scene = renderer.scene, let lens = renderer.pointOfView,
    let node = scene.rootNode.childNode(withName: "robot", recursively: true)
  else { throw CocoaError(.fileReadCorruptFile) }
  // What the app's frame driver does before each frame.
  let layout = FrameLayout(shown: nil, sample: SIMD2(pose[0], pose[1]), follows: false)
  node.simdPosition = vec(layout.chassis)
  node.simdOrientation = simd_quatf(angle: Float(pose[2]), axis: SIMD3(0, 0, 1))
  lens.simdTransform = camera.matrix
  robot(node, scene.rootNode)
  return picture(scene, lens)
}

@MainActor private func footprint() -> Double {
  var info = task_vm_info_data_t()
  var count = mach_msg_type_number_t(MemoryLayout<task_vm_info_data_t>.size / MemoryLayout<integer_t>.size)
  _ = withUnsafeMutablePointer(to: &info) {
    $0.withMemoryRebound(to: integer_t.self, capacity: Int(count)) {
      task_info(mach_task_self_, task_flavor_t(TASK_VM_INFO), $0, &count)
    }
  }
  return Double(info.phys_footprint) / 1_048_576
}

/// One robot in its own process: the time to open Mechanics up to the first
/// picture, the time of a further frame with a joint moved, and the memory.
@MainActor private func measure(_ which: String, _ record: RobotRecord, library: URL) throws {
  let renderer = SCNRenderer(device: nil, options: nil)
  let before = footprint()
  let start = CACurrentMediaTime()
  let staged: StagedRobot
  var pose: (Double) -> Void = { _ in }
  if which == "old" {
    let rig = try DrawnRig(url: record.description, dark: false)
    let reference = DrawnReference(rig)
    pose = { reference.apply(moved(rig.modelID.rawValue, laser: rig.scanner != nil), running: true); _ = reference.setBrushes(($0, $0)) }
    staged = rig.staged
  } else {
    let rig = try MechanicsRig(mesh: RobotMesh.read(record.description, library: library), dark: false, library: library)
    pose = { _ = rig.display(moved(rig.profile, laser: rig.hasScanner), running: true, time: ($0, $0)) }
    staged = rig.staged
  }
  let stage = MechanicsStage(robot: staged, dark: false)
  stage.frame(OrbitCamera(), .pair, aspect: 4.0 / 3)
  renderer.scene = stage.scene
  renderer.pointOfView = stage.lens
  SCNTransaction.flush()
  _ = renderer.snapshot(atTime: 0, with: half, antialiasingMode: .multisampling4X)
  let opened = CACurrentMediaTime()
  for i in 1...60 {
    pose(Double(i) / 120)
    SCNTransaction.flush()
    _ = renderer.snapshot(atTime: Double(i) / 60, with: half, antialiasingMode: .multisampling4X)
  }
  let frame = (CACurrentMediaTime() - opened) / 60
  print(String(format: "COST %@ %@ open %.0f ms, frame %.1f ms, memory +%.0f MB", which, record.directory,
    (opened - start) * 1000, frame * 1000, footprint() - before))
}

@main @MainActor enum Pictures {
  static func main() throws {
    let arguments = CommandLine.arguments
    let library = URL(fileURLWithPath: arguments[1])
    let folder = URL(fileURLWithPath: arguments[2], isDirectory: true)
    NSApplication.shared.setActivationPolicy(.prohibited)
    RobotCatalog.library = library
    if arguments.count == 5 {
      try measure(arguments[3], RobotRecord.all.first { $0.directory == arguments[4] }!, library: library)
      return
    }
    for record in RobotRecord.all {
      try autoreleasepool {
        let drawn = try DrawnRig(url: record.description, dark: false)
        let mesh = try RobotMesh.read(record.description, library: library)
        let rig = try MechanicsRig(mesh: mesh, dark: false, library: library)
        let name = record.directory
        for (view, camera, subject) in views {
          try pair(stagePicture(drawn.staged, camera, subject), stagePicture(rig.staged, camera, subject),
            "\(name)-\(view)", folder)
        }
        let drawnDark = try DrawnRig(url: record.description, dark: true)
        let dark = try MechanicsRig(mesh: mesh, dark: true, library: library)
        try pair(stagePicture(drawnDark.staged, OrbitCamera(), .pair, dark: true),
          stagePicture(dark.staged, OrbitCamera(), .pair, dark: true), "\(name)-open-dark", folder)
        let reference = DrawnReference(drawn)
        let step = moved(rig.profile, laser: rig.hasScanner)
        reference.apply(step, running: true)
        _ = reference.setBrushes((0.013, 0.065))
        _ = rig.display(step, running: true, time: (0.013, 0.065))
        let low = OrbitCamera(yaw: -0.6, elevation: 0.2, zoom: 1.3)
        try pair(stagePicture(drawn.staged, low, .robot), stagePicture(rig.staged, low, .robot),
          "\(name)-joints", folder)
        let geometry = try RobotCatalog.robot(record.name).geometry
        for iso in [false, true] {
          try pair(
            housePicture(geometry, iso: iso) { node, _ in
              for disk in sceneDisks(geometry).childNodes.dropFirst(2) { node.addChildNode(disk) }
            },
            housePicture(geometry, iso: iso) { node, world in
              SceneRobot.stand(mesh, in: node.childNodes[0], lights: world, dark: false)
            }, "\(name)-house-\(iso ? "isometric" : "above")", folder)
        }
      }
      print("PICTURES \(record.directory)")
    }
    // A robot without mesh files.
    let other = URL(fileURLWithPath: "robots/k10-plus/robot.sdf")
    let mesh = try RobotMesh.read(other, library: library)
    let rig = try MechanicsRig(mesh: mesh, dark: false, library: library)
    for (view, camera, subject) in views where subject == .robot {
      try pair(nil, stagePicture(rig.staged, camera, subject), "k10-plus-\(view)", folder)
    }
    for (view, camera) in [("open", OrbitCamera()), ("top", .overhead(.robot, underside: false))] {
      try pair(nil, stagePicture(rig.staged, camera, .robot), "k10-plus-\(view)", folder)
    }
    let geometry = try RobotCatalog.robot(other.path).geometry
    for iso in [false, true] {
      try pair(nil, housePicture(geometry, iso: iso) { node, world in
        SceneRobot.stand(mesh, in: node.childNodes[0], lights: world, dark: false)
      }, "k10-plus-house-\(iso ? "isometric" : "above")", folder)
    }
    print("PICTURES k10-plus")
  }
}
