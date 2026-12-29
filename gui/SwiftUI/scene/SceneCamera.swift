// SPDX-License-Identifier: Apache-2.0
import Combine
import CoreGraphics

/// Where the scene camera stands. The window owns it, so the view stays put
/// when the pane moves between the split layout and the whole window.
@MainActor final class SceneCamera: ObservableObject {
  @Published var overhead = false
  @Published var quarter = 0
  @Published var zoom: Double = 1
  nonisolated static let zoomRange = SharedData.zoomMin...SharedData.zoomMax
  @Published var pan = CGSize.zero

  /// On leaving follow, keep the same framing around the point last shown.
  /// Only the whole-scene command returns to the fit-all scale.
  private enum Focus: Equatable {
    case wholeScene, robot, fixed(SIMD2<Double>)
  }
  @Published private var focus = Focus.robot

  /// The bench switches directly between the robot and the whole scene.
  var follow: Bool {
    get { focus == .robot }
    set { focus = newValue ? .robot : .wholeScene }
  }

  var fixedCentre: SIMD2<Double>? {
    if case .fixed(let centre) = focus { return centre }
    return nil
  }

  func setFollow(_ enabled: Bool, at centre: SIMD2<Double>?) {
    guard enabled != follow else { return }
    if enabled {
      guard centre != nil else { return }
      pan = .zero
      focus = .robot
    } else {
      focus = centre.map(Focus.fixed) ?? .wholeScene
    }
  }

  /// Zoom by `factor`, within the range.
  func zoom(by factor: Double) { zoom = Self.clamped(zoom * factor) }
  nonisolated static func clamped(_ zoom: Double) -> Double {
    min(zoomRange.upperBound, max(zoomRange.lowerBound, zoom))
  }

  func showWholeScene() {
    focus = .wholeScene
    zoom = 1
    pan = .zero
  }
}
