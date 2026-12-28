// SPDX-License-Identifier: Apache-2.0
import AppKit
import SceneKit

extension SessionChecks {
  /// Scene files as the app reads them: optional members, a mesh named
  /// relative to the scene, its display file, the engine's command through the
  /// runtime library, a start pose of the app's own, the scene list with
  /// Open Scene… remembered, and the engine's refusal shown. Needs the runtime
  /// library, no firmware image.
  @MainActor static func checkScenes(runtime: URL) async throws {
    let fm = FileManager.default
    let directory = fm.temporaryDirectory.appendingPathComponent("scene checks \(UUID().uuidString)")
    try fm.createDirectory(at: directory, withIntermediateDirectories: false)
    defer { try? fm.removeItem(at: directory) }
    let grid = "######..##..######"
    func write(_ name: String, _ text: String) throws -> URL {
      let url = directory.appendingPathComponent(name)
      #if LOCAL_SCENE_FIXTURES
      // The test owns a fresh directory. On a restricted external volume,
      // Foundation cannot use its volume-wide item replacement directory.
      try Data(text.utf8).write(to: url)
      #else
      try text.write(to: url, atomically: true, encoding: .utf8)
      #endif
      return url
    }
    let members = #""width":6,"height":3,"cell":0.5,"grid":"\#(grid)""#
    let gridScene = try write(
      "grid.json",
      #"{"#
        + members
        + #","start":[1.25,0.75,0],"dockApproach":[1.75,0.75,1.5],"drop":[1.05,0.5,1.05,1.25],"wall":[1.5,0.75,0],"stairs":[1.5,0.75,3.141592653589793]}"#)
    let bare = try SceneFile.read(from: try write("bare.json", "{" + members + "}"))
    precondition(bare.name == "bare" && bare.start == [1.5, 0.75, 0] && bare.drop == nil)
    precondition(bare.wall == nil && bare.stairs == nil && bare.segments.isEmpty && bare.mesh == nil)
    let sceneFile = try SceneFile.read(from: gridScene)
    precondition(sceneFile.start == [1.25, 0.75, 0] && sceneFile.edge == [1.05, 0.5, 1.05, 1.25] && sceneFile.stairs?.count == 3)
    // A mesh named relative to the scene, its display file made for this
    // grid; the step edge is the mesh's business then.
    let triangle: [Float] = [0, 0, 0, 3, 0, 0, 3, 1.5, 0]
    let view = #"{"grid":"\#(grid)","groups":{"12345":\#(triangle)}}"#
    try fm.createDirectory(at: directory.appendingPathComponent("meshes"), withIntermediateDirectories: false)
    _ = try write("meshes/room.mesh.view", view)
    let meshScene = try write(
      "mesh scene.json", "{" + members + #","drop":[1.05,0.5,1.05,1.25],"mesh":"meshes/room.mesh"}"#)
    let drawn = try SceneFile.read(from: meshScene)
    precondition(drawn.mesh?.path == directory.appendingPathComponent("meshes/room.mesh").standardizedFileURL.path)
    precondition(drawn.meshView?.groups["12345"] == triangle && drawn.meshViewProblem == nil && drawn.edge == nil)
    // A display file for another grid, or none: the grid is drawn.
    _ = try write("meshes/other.mesh.view", #"{"grid":"..","groups":{}}"#)
    let other = try SceneFile.read(
      from: try write("other.json", "{" + members + #","mesh":"meshes/other.mesh"}"#))
    precondition(other.meshView == nil && other.meshViewProblem?.contains("another grid") == true)
    let missing = try SceneFile.read(
      from: try write("missing.json", "{" + members + #","mesh":"/nowhere/x.mesh"}"#))
    precondition(missing.meshView == nil && missing.meshViewProblem != nil && missing.mesh != nil)
    // A `view` member names the display file instead of `<mesh>.view`; the
    // engine takes the scene with it and with a `name`, and names neither.
    try fm.createDirectory(at: directory.appendingPathComponent("views"), withIntermediateDirectories: false)
    _ = try write("views/taller.view", view)
    let viewedScene = try write(
      "viewed.json", "{" + members + #","name":"Named house","mesh":"meshes/room.mesh","view":"views/taller.view"}"#)
    let viewed = try SceneFile.read(from: viewedScene)
    precondition(viewed.name == "Named house" && viewed.viewFile?.lastPathComponent == "taller.view")
    precondition(viewed.meshView?.groups["12345"] == triangle)
    try checkDrawing(directory, runtime: runtime, grid: members)
    // Without a mesh a view draws nothing: the grid is what the engine simulates.
    let viewOnly = try SceneFile.read(
      from: try write("view-only.json", "{" + members + #","view":"views/taller.view"}"#))
    precondition(viewOnly.mesh == nil && viewOnly.viewFile == nil && viewOnly.meshView == nil)
    // The bundle's scenes, the default first; Open Scene… adds one and both
    // the list and the choice are remembered.
    let bundleURL = directory.appendingPathComponent("Test.bundle")
    try fm.createDirectory(at: bundleURL.appendingPathComponent("Contents"), withIntermediateDirectories: true)
    let info: [String: Any] = [
      "CFBundleIdentifier": "org.iot-liberator.sweepersim.scene-checks",
      "DefaultScene": gridScene.path, "SceneReferences": [meshScene.path, gridScene.path],
    ]
    try PropertyListSerialization.data(fromPropertyList: info, format: .xml, options: 0)
      .write(to: bundleURL.appendingPathComponent("Contents/Info.plist"))
    let bundle = Bundle(url: bundleURL)!
    let suite = "org.iot-liberator.sweepersim.scene-checks.\(UUID().uuidString)"
    let defaults = UserDefaults(suiteName: suite)!
    defer { defaults.removePersistentDomain(forName: suite) }
    let library = SceneLibrary(bundle: bundle, defaults: defaults, environment: [:])
    let paths = { (lib: SceneLibrary) in lib.entries.map(\.url.path) }
    precondition(paths(library) == [gridScene.path, meshScene.path] && library.current?.path == gridScene.path)
    precondition(library.entries.map(\.title) == ["grid", "mesh scene"])
    library.open(viewedScene)
    precondition(library.entries.last?.title == viewedScene.deletingPathExtension().lastPathComponent)
    await library.refresh?.value
    precondition(library.entries.last?.title == "Named house")
    library.remove(viewedScene)
    let opened = directory.appendingPathComponent("bare.json")
    library.open(opened)
    precondition(library.current?.path == opened.path && library.entries.count == 3 && !library.entries[2].configured)
    let again = SceneLibrary(bundle: bundle, defaults: defaults, environment: [:])
    precondition(again.current?.path == opened.path && paths(again) == paths(library))
    again.select(meshScene)
    precondition(SceneLibrary(bundle: bundle, defaults: defaults, environment: [:]).current?.path == meshScene.path)
    again.open(opened)
    again.remove(opened)
    precondition(again.current?.path == gridScene.path && again.entries.count == 2)
    let unavailable = directory.appendingPathComponent("unavailable.json")
    again.open(unavailable)
    let restored = SceneLibrary(bundle: bundle, defaults: defaults, environment: [:])
    await restored.refresh?.value
    precondition(restored.current == gridScene && !paths(restored).contains(unavailable.path))
    again.open(viewedScene)
    again.remove(viewedScene)
    again.select(meshScene)
    await again.refresh?.value
    precondition(again.current == meshScene && !paths(again).contains(viewedScene.path))
    // Outside a bundle (these checks), the environment names the default.
    let empty = directory.appendingPathComponent("Empty.bundle")
    try fm.createDirectory(at: empty.appendingPathComponent("Contents"), withIntermediateDirectories: true)
    try PropertyListSerialization.data(
      fromPropertyList: ["CFBundleIdentifier": "org.iot-liberator.sweepersim.empty"], format: .xml, options: 0
    ).write(to: empty.appendingPathComponent("Contents/Info.plist"))
    let fallback = SceneLibrary(
      bundle: Bundle(url: empty)!, defaults: UserDefaults(suiteName: suite + ".empty")!,
      environment: ["SWEEPERSIM_SCENE": meshScene.path])
    defer { UserDefaults.standard.removePersistentDomain(forName: suite + ".empty") }
    precondition(paths(fallback) == [meshScene.path] && fallback.current?.path == meshScene.path)
    print("SCENES_OK optional members, relative mesh, its view or a named one, engine command, placed start, list with names remembered")
  }

  /// A `view` that names a drawing in the robots' mesh format, here a made-up
  /// 2 x 1 m floor with a red texture: over its left half a blue pane seen
  /// through, over its right half a green face turned down, which is not drawn.
  @MainActor private static func checkDrawing(_ directory: URL, runtime: URL, grid: String) throws {
    let fm = FileManager.default
    let folder = directory.appendingPathComponent("drawn")
    try fm.createDirectory(at: folder, withIntermediateDirectories: false)
    let material = { (color: String, texture: String) in
      #"{"color":\#(color),"emission":[0,0,0],"metalness":0,"roughness":1,"specular":0,"texture":\#(texture)}"#
    }
    let materials = [material("[1,1,1,1]", #""floor.png""#), material("[0,0,1,0.5]", "null"), material("[0,1,0,1]", "null")]
    let part = { (i: Int) in #"{"bone":"Case","material":\#(i),"firstIndex":\#(6 * i),"indexCount":6}"# }
    let manifest = #"{"version":1,"id":0,"vertexCount":12,"indexCount":18,"parts":[\#((0..<3).map(part).joined(separator: ","))],"materials":[\#(materials.joined(separator: ","))],"pivots":{"Case":[0,0,0]}}"#
    try Data(manifest.utf8).write(to: folder.appendingPathComponent("scene.json"))
    var data = Data()
    func quad(_ x: Float, _ width: Float, _ z: Float, down: Bool) {
      var corners: [(Float, Float)] = [(x, 0), (x + width, 0), (x + width, 1), (x, 1)]
      if down { corners.reverse() }
      for (px, py) in corners {
        for value: Float in [px, py, z, 0, 0, down ? -1 : 1, 0, 0] { withUnsafeBytes(of: value) { data.append(contentsOf: $0) } }
      }
    }
    quad(0, 2, 0, down: false)
    quad(0, 1, 1, down: false)
    quad(1, 1, 1, down: true)
    for face: UInt32 in [0, 4, 8] {
      for index in [0, 1, 2, 0, 2, 3] { withUnsafeBytes(of: face + UInt32(index)) { data.append(contentsOf: $0) } }
    }
    try data.write(to: folder.appendingPathComponent("mesh.bin"))
    let red = NSBitmapImageRep(bitmapDataPlanes: nil, pixelsWide: 2, pixelsHigh: 2, bitsPerSample: 8, samplesPerPixel: 4,
      hasAlpha: true, isPlanar: false, colorSpaceName: .deviceRGB, bytesPerRow: 8, bitsPerPixel: 32)!
    for i in 0..<4 { red.setColor(NSColor(deviceRed: 0.8, green: 0, blue: 0, alpha: 1), atX: i % 2, y: i / 2) }
    try red.representation(using: .png, properties: [:])!.write(to: folder.appendingPathComponent("floor.png"))

    let file = directory.appendingPathComponent("drawn.json")
    try Data(("{" + grid + #","mesh":"meshes/room.mesh","view":"drawn"}"#).utf8).write(to: file)
    let scene = try SceneFile.read(from: file, runtime: runtime)
    precondition(scene.hasDisplay && scene.meshView == nil && scene.meshViewProblem == nil)
    precondition(scene.drawing?.textures["floor.png"]?.width == 2)

    let world = SCNScene()
    world.rootNode.addChildNode(makeSceneNode(scene, .night))
    let lens = SCNNode()
    lens.camera = SCNCamera()
    lens.camera?.usesOrthographicProjection = true
    lens.camera?.orthographicScale = 0.5
    lens.simdPosition = SIMD3(1, 0.5, 5)
    world.rootNode.addChildNode(lens)
    if let device = MTLCreateSystemDefaultDevice() {
      let renderer = SCNRenderer(device: device)
      renderer.scene = world
      renderer.pointOfView = lens
      let picture = renderer.snapshot(atTime: 0, with: CGSize(width: 200, height: 100), antialiasingMode: .none)
      let pixels = NSBitmapImageRep(data: picture.tiffRepresentation!)!
      let at = { (x: Double) in
        pixels.colorAt(x: Int(Double(pixels.pixelsWide) * x), y: pixels.pixelsHigh / 2)!.usingColorSpace(.sRGB)!
      }
      let left = at(0.25), right = at(0.75)
      precondition(left.redComponent > 0.2 && left.blueComponent > 0.2, "the floor is seen through the pane: \(left)")
      precondition(right.redComponent > 0.4 && right.greenComponent < 0.2, "a face turned away is not drawn: \(right)")
    }

    // A broken drawing is not drawn, and says which file and why.
    try Data("short".utf8).write(to: folder.appendingPathComponent("mesh.bin"))
    let broken = try SceneFile.read(from: file, runtime: runtime)
    precondition(!broken.hasDisplay && broken.meshViewProblem?.contains("mesh.bin has 5 bytes") == true)
  }
}
