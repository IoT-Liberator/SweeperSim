// SPDX-License-Identifier: Apache-2.0

/// One line of the joints: a value, or a left and a right one.
struct Joint: Decodable, Equatable {
  let label: String
  let value: String
  let right: String?
}

/// The joints of one physics step, in the units of the plots.
struct Joints: Decodable {
  var single = [Joint]()
  var paired = [Joint]()
}

private struct JointsAsk: Encodable {
  let run: UInt64
  let lidar: Bool
  let tick: UInt64
}

extension RobotRun {
  /// The joints of the physics step at `tick`.
  func joints(at tick: UInt64, lidar: Bool) -> Joints {
    let ask = JointsAsk(run: shownRun, lidar: lidar, tick: tick)
    return AppWords.read(Joints.self, "joints", ask, of: handle) ?? Joints()
  }
}
