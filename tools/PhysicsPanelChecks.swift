// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Deliberately unequal sides, opposite signs and a nonzero spring preload
/// make a left/right swap or a travel-for-compression substitution visible.
func checkPhysicsPanel() {
  for physicsTab in [false, true] {
    let live = analyzerLastTick(transfer: 10, physics: 20, cursor: nil, followingPhysics: physicsTab)
    precondition(live == (physicsTab ? 20 : 10))
    for (transfer, physics) in [(UInt64(10), UInt64(20)), (20, 10)] {
      let last = analyzerLastTick(
        transfer: transfer, physics: physics, cursor: 15, followingPhysics: physicsTab)
      precondition(last == 20)
    }
  }
  precondition(analyzerLastTick(transfer: nil, physics: 30, cursor: nil, followingPhysics: true) == 30)
  var row = PhysicsV1()
  row.run = 2
  row.sequence = 4
  row.ticks = 3 * PhysicsV1.stepTicks
  row.roll = .pi / 4
  row.pitch = -.pi / 3
  row.accelX = -1.25
  row.accelY = 2
  row.accelZ = 9.80665
  row.yawRate = -.pi / 2
  row.suspensionL = 0.001
  row.suspensionR = -0.003
  row.compressionL = 0.011
  row.compressionR = 0.007
  row.speedL = 2 * .pi
  row.speedR = -.pi
  row.rimL = 0.20
  row.rimR = -0.10
  row.loadL = 9
  row.loadR = 17
  row.flags = 4
  row.swivel = 3 * .pi
  row.bumper = -0.0045
  let expected: [PhysicsLane: Double] = [
    .roll: 45, .pitch: -60, .accelX: -1.25, .accelY: 2, .accelZ: 9.80665, .yawRate: -90,
    .springL: 11, .springR: 7, .wheelL: 60, .wheelR: -30, .rimL: 0.20, .rimR: -0.10,
    .loadL: 9, .loadR: 17, .slipL: 1, .slipR: 0, .castor: 540, .bumper: 4.5,
  ]
  precondition(expected.count == PhysicsLane.allCases.count)
  for (lane, value) in expected { precondition(abs(lane.value(row) - value) < 1e-10) }
  let scales = PhysicsWindow.scales([row])
  precondition(scales[PhysicsLane.loadL.scaleGroup] == 32)
  precondition(scales[PhysicsLane.loadR.scaleGroup] == 32)
  precondition(scales[PhysicsLane.wheelR.scaleGroup] == 64)
  let window = PhysicsWindow(end: row.ticks + PhysicsV1.stepTicks - 1, span: 72_000)
  precondition(window.firstTick <= row.ticks && row.ticks < window.start)
  precondition(window.current([row]) == row)
  let next = PhysicsWindow(end: window.end + 1, span: 72_000)
  precondition(next.current([row]) == nil)
  var second = row
  second.sequence += 1
  second.ticks += PhysicsV1.stepTicks
  precondition(PhysicsWindow.adjacent(row, second))
  precondition(next.current([row, second]) == second)
  second.epoch += 1
  precondition(!PhysicsWindow.adjacent(row, second))
  second.epoch -= 1
  second.sequence += 1
  precondition(!PhysicsWindow.adjacent(row, second))
  second.sequence -= 1
  second.ticks += PhysicsV1.stepTicks
  precondition(!PhysicsWindow.adjacent(row, second))
  print("PHYSICS_PANEL_OK \(expected.count) lanes, signed pairs, preload, sub-step cursor, gaps")
}
