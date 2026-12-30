// SPDX-License-Identifier: Apache-2.0

/// Where the simulation truly is, as the scene draws it: a truth row in the
/// MCU's ticks, with the run it belongs to.
struct BrushTruth: Equatable, Sendable {
  var run: UInt32 = 0
  var sequence: UInt64 = 0
  var ticks: UInt64 = 0
  /// Axle midpoint and heading in scene metres and radians (not wrapped).
  var x = 0.0, y = 0.0, yaw = 0.0
  /// Height of the axle point, roll and pitch.
  var z = 0.0, roll = 0.0, pitch = 0.0
  /// The scanner turntable's axis in scene metres.
  var scannerX = 0.0, scannerY = 0.0
  /// The turntable's beam relative to the robot's heading, radians
  /// counterclockwise, and its speed in rpm.
  var head = 0.0, rpm = 0.0
  /// The head's place among the scanner's samples, 0 up to `bins`.
  var bin = 0.0
  /// The scanner's optical plane at its axis, and the floor the robot
  /// started on, in the mesh's own vertical frame (`z` counts from the floor).
  var scannerZ = 0.0, floorZ = 0.0
  var flags: UInt32 = 0
  var bins: UInt32 = 0

  var hasHead: Bool { flags & 1 != 0 }
  var spinning: Bool { flags & 2 != 0 }
}

/// Tells where the robot truly is: any thread asks, without waiting for the
/// engine.
protocol TruePlace: AnyObject, Sendable {
  var truth: BrushTruth? { get }
}
