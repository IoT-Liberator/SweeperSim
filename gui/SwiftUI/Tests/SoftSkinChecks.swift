// SPDX-License-Identifier: Apache-2.0
import SceneKit
import simd

extension SessionChecks {
  @MainActor static func checkSoftSkin(runtime url: URL) throws {
    let directory = FileManager.default.temporaryDirectory.appendingPathComponent(UUID().uuidString)
    try FileManager.default.createDirectory(at: directory, withIntermediateDirectories: false)
    defer { try? FileManager.default.removeItem(at: directory) }
    let file = directory.appendingPathComponent("two skins.xml")
    let scene = directory.appendingPathComponent("scene.json")
    let xml = """
      <soft>
        <sack center="1.3 2 0.26" size="1 1 0.65" floor="0"/>
        <upholstery center="3 2 0.2" size="1.6 0.8 0.4" thickness="0.022"/>
      </soft>
      """
    try Data(xml.utf8).write(to: file)
    let json = #"{"width":5,"height":3,"cell":1,"grid":"...............","soft":"two skins.xml"}"#
    try Data(json.utf8).write(to: scene)
    let sceneFile = try SceneFile.read(from: scene, runtime: url)
    precondition(sceneFile.softPreview?.file == file.standardizedFileURL)
    let layer = SoftSkinLayer(), root = SCNNode()
    layer.show(sceneFile.softPreview, in: root)
    guard let mesh = root.childNodes.first?.geometry else { preconditionFailure("Missing soft preview") }
    let count = mesh.elements[0].primitiveCount
    precondition(count > 12 && mesh.sources(for: .vertex)[0].vectorCount == count * 3)
    precondition(mesh.sources(for: .color)[0].vectorCount == count * 3)
    let bounds = mesh.boundingBox
    precondition(bounds.min.x < 0.85 && bounds.max.x > 3.75 && bounds.max.z > 0.55)

    // On attachment the actual session's loader must replace the old
    // preview, even if it is still waiting for its first live sample.
    let live = Snapshots(runtime: try NativeRuntime.open(library: url))
    try Data(xml.replacingOccurrences(of: "1.3 2", with: "1.4 2").utf8).write(to: file)
    layer.reader = live
    precondition(live.wantsSkin)
    let newMin = root.childNodes[0].boundingBox.min.x
    precondition(abs(newMin - bounds.min.x - 0.1) < 1e-5, "Stale pre-run preview")
    let oversized = xml + String(repeating: " ", count: 1 << 20)
    for (contents, element) in [(oversized, "<soft>"), (xml.replacingOccurrences(of: "0.022", with: "0"), "upholstery")] {
      try Data(contents.utf8).write(to: file)
      do {
        _ = try SceneFile.read(from: scene, runtime: url)
        preconditionFailure("Accepted an invalid soft preview")
      } catch {
        let reason = error.localizedDescription
        precondition(reason.contains(file.lastPathComponent) && reason.contains(element), reason)
      }
    }
    print("SOFT_PREVIEW_OK attached runtime, updated scene, oversized XML, file and element diagnostics")

    let told = Snapshots()
    layer.reader = told
    precondition(!layer.refresh(), "A run that told nothing replaced the preview")
    func triangle(_ x: Float) -> [Float] { [1, x, 2, 0.15, 1, 2, 0.1, 1, 2.1, 0.1] }
    told.tell(skin: triangle(0.9))
    precondition(layer.refresh() && !layer.refresh())
    let node = root.childNodes[0]
    precondition(abs(node.boundingBox.min.x - 0.9) < 1e-6)
    told.tell(skin: triangle(0.84))
    precondition(layer.refresh() && abs(node.boundingBox.min.x - 0.84) < 1e-6)
    layer.reader = nil
    precondition(!layer.refresh() && node.geometry != nil)
    layer.show(nil, in: root)
    precondition(root.childNodes.isEmpty)
    print("SOFT_SKIN_OK preview \(count) triangles, map coordinates, told skin, hold, clear")
  }
}
