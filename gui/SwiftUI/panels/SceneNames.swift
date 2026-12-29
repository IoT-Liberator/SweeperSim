// SPDX-License-Identifier: Apache-2.0
import SwiftUI

/// The words that lie on the scene: the bumper's mark, the dock's and the
/// rooms' names, the robot's room numbers and the scale bar.
struct SceneNames: View {
  @ObservedObject var ui: RobotUI
  let run: RobotRun
  @ObservedObject var bump: BumpMark
  let sceneFile: SceneFile
  let camera: SceneProjection
  /// The pose the camera was made with.
  let pose: [Double]
  /// The whole robot map is laid over the scene.
  let fullMap: Bool
  /// The station's model stands in the scene: seen aslant it needs no mark.
  var stationDrawn = false

  var body: some View {
    // In order of rank: a later one that would cover an earlier one is left out.
    SceneLabelLayout {
      scaleBar.layoutValue(key: SceneLabelPlace.self, value: .corner)
      if ui.showContacts, let time = bump.time { bumpLabel(time) }
      if let dock = sceneFile.dock, !stationDrawn || LidarDepth.isOverhead(elevation: camera.elevation) {
        plate { Label(L.sceneDock, systemImage: "bolt.fill").fontWeight(.semibold) }
          .layoutValue(key: SceneLabelPlace.self, value: .centre(camera.project(dock[0], dock[1], 0.1)))
      }
      if ui.showZones {
        ForEach(sceneFile.segments) { room in
          plate { Text(room.name).fontWeight(.semibold) }
            .layoutValue(key: SceneLabelPlace.self, value: .centre(camera.project(room.x, room.y)))
        }
      }
      if ui.showRobotMap && run.tellsMap || fullMap, let rooms = run.robotMap.rooms, let fit = run.robotMap.fit {
        ForEach(rooms.labels, id: \.id) { label in
          let at = fit.scene(rooms.centreMM(label))
          plate { Text("\(label.id)").fontWeight(.bold).monospacedDigit() }
            .accessibilityLabel(Text("\(L.mapRooms) \(label.id)"))
            .layoutValue(key: SceneLabelPlace.self, value: .centre(camera.project(at.x, at.y, 0.1)))
        }
      }
    }
  }

  private func plate<Content: View>(@ViewBuilder _ content: () -> Content) -> some View {
    content()
      .font(.caption).lineLimit(1).fixedSize()
      .padding(.horizontal, 6).padding(.vertical, 3)
      .background(.regularMaterial, in: RoundedRectangle(cornerRadius: 6))
  }

  /// Beside the robot, level with the lower edge of its shell.
  private func bumpLabel(_ time: Double) -> some View {
    let geometry = try? run.geometry.get()
    let centre = geometry?.shellCentre(x: pose[0], y: pose[1], yaw: pose[2]) ?? CGPoint(x: pose[0], y: pose[1])
    let at = camera.project(centre.x, centre.y)
    let radius = (geometry?.radius ?? 0.17) * camera.px
    return plate {
      Text(L.sceneBump(time: String(format: "%.2f", time)))
        .fontWeight(.semibold).monospacedDigit().foregroundStyle(Theme.danger)
    }
    .overlay(RoundedRectangle(cornerRadius: 6).strokeBorder(Theme.danger))
    .layoutValue(key: SceneLabelPlace.self, value: .beside(CGPoint(x: at.x + radius + 7, y: at.y + radius / 2)))
  }

  private var scaleBar: some View {
    let metres = ScaleBar.metres(pointsPerMetre: camera.px, width: camera.size.width)
    return plate {
      HStack(spacing: 6) {
        Path { path in
          let width = metres * camera.px
          path.move(to: CGPoint(x: 0, y: 4))
          path.addLine(to: CGPoint(x: width, y: 4))
          for x in [0, width] {
            path.move(to: CGPoint(x: x, y: 0))
            path.addLine(to: CGPoint(x: x, y: 8))
          }
        }
        .stroke(Color.primary, lineWidth: 1.5)
        .frame(width: metres * camera.px, height: 8)
        Text(ScaleBar.title(metres)).monospacedDigit()
      }
    }
    .accessibilityElement(children: .ignore)
    .accessibilityLabel(Text(ScaleBar.title(metres)))
  }
}

private struct SceneLabelPlace: LayoutValueKey {
  enum Place {
    case centre(CGPoint)
    /// To the right of the point, pushed back into the view.
    case beside(CGPoint)
    /// The lower right corner of the view.
    case corner
  }
  static let defaultValue = Place.corner
}

/// Puts each label in its place, those that would cover another or be cut
/// outside the view.
private struct SceneLabelLayout: Layout {
  func sizeThatFits(proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) -> CGSize {
    proposal.replacingUnspecifiedDimensions()
  }

  func placeSubviews(in bounds: CGRect, proposal: ProposedViewSize, subviews: Subviews, cache: inout ()) {
    let boxes = subviews.map { view in
      let size = view.sizeThatFits(.unspecified)
      switch view[SceneLabelPlace.self] {
      case .centre(let at): return SceneLabels.box(at, size)
      case .beside(let at):
        return CGRect(
          x: max(4, min(at.x, bounds.width - size.width - 4)),
          y: max(4, min(at.y, bounds.height - size.height - 4)), width: size.width, height: size.height)
      case .corner:
        return CGRect(
          x: bounds.width - size.width - 12, y: bounds.height - size.height - 12, width: size.width,
          height: size.height)
      }
    }
    for ((view, box), kept) in zip(zip(subviews, boxes), SceneLabels.kept(boxes, in: bounds.size)) {
      let at = kept ? CGPoint(x: bounds.minX + box.minX, y: bounds.minY + box.minY) : CGPoint(x: -10_000, y: -10_000)
      view.place(at: at, proposal: ProposedViewSize(box.size))
    }
  }
}
