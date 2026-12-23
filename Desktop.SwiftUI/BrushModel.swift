// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Visibility and enablement of the two layer controls before a session.
/// The Rust view owns the sweeps and the brush positions, radii and speeds.
struct BrushControls {
  let main, side: Bool

  init(url: URL) throws {
    let document = try XMLDocument(contentsOf: url, options: .nodeLoadExternalEntitiesNever)
    guard let model = document.rootElement()?.elements(forName: "model").first,
          let tools = model.elements(forName: "sim:cleaning_mechanisms").first
    else { throw CocoaError(.fileReadCorruptFile) }

    func field(_ node: XMLElement, _ tag: String) -> String? {
      node.elements(forName: "sim:" + tag).first?.stringValue?.trimmingCharacters(in: .whitespacesAndNewlines)
    }
    func positive(_ node: XMLElement, _ tag: String) -> Bool {
      guard let text = field(node, tag), let value = Double(text) else { return false }
      return value.isFinite && value > 0
    }
    func location(_ node: XMLElement, _ tag: String) -> Bool {
      guard let fields = field(node, tag)?.split(whereSeparator: \.isWhitespace) else { return false }
      return fields.count == 3 && fields.allSatisfy { Double($0)?.isFinite == true }
    }
    let covered = tools.elements(forName: "sim:mop_module").contains {
      field($0, "attached") == "true" && field($0, "disables_main_brush") == "true"
    }
    main = !covered && tools.elements(forName: "sim:main_brush").contains {
      positive($0, "width") && location($0, "position")
    }
    let sides = tools.elements(forName: "sim:side_brush") + tools.elements(forName: "sim:side_brushes")
    side = sides.contains { brush in
      positive(brush, "rpm_normal") && positive(brush, "sweep_radius")
        && ["position", "left_position", "right_position"].contains { location(brush, $0) }
    }
  }
}
