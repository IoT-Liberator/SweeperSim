// SPDX-License-Identifier: Apache-2.0
import Foundation

/// Deliberately unequal sides, opposite signs and a nonzero spring preload
/// make a left/right swap or a compression-for-travel substitution visible.
func checkPhysicsPanel() {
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
  row.flags = 4 | 32
  row.swivel = 3 * .pi
  row.bumper = -0.0045

  let layout = PhysicsLayout.shared
  precondition(layout.spansMS.first == 1 && layout.spansMS.last == 120_000)
  precondition(layout.spansMS.contains(layout.defaultSpanMS))
  precondition(layout.lanes.map(\.lines.count) == [2, 2, 1, 1, 2, 2, 2, 2, 2, 1, 1])
  for lane in layout.lanes {
    for key in [lane.title] + lane.lines.map(\.name) {
      if let key { precondition(!physicsWord(key).isEmpty) }
    }
  }
  let expected: [[Double]] = [
    [45, -60], [-1.25, 2], [9.80665], [-.pi / 2], [1, -3], [60, -30], [0.2, -0.1], [9, 17], [1, 0], [180], [4.5],
  ]
  for (lane, values) in zip(layout.lanes, expected) {
    for (line, value) in zip(lane.lines, values) { precondition(abs(line.read(row)! - value) < 1e-10) }
  }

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

  // Nine steps with one lost and a new world, step held and several to a pixel.
  var steps = (1...9).map { n in
    var step = row
    step.sequence = UInt64(n)
    step.ticks = UInt64(n) * PhysicsV1.stepTicks
    return step
  }
  steps.remove(at: 2)
  for i in 5..<steps.count { steps[i].epoch = 1 }
  let nine = PhysicsWindow(end: 9 * PhysicsV1.stepTicks, span: 9 * PhysicsV1.stepTicks)
  for columns in [900, 3] {
    precondition(nine.plot(layout.lanes[0], steps, columns: columns).lines.map(\.count) == [3, 3])
  }
  // A step holds from where it is to the cursor.
  let held = PhysicsWindow(end: PhysicsV1.stepTicks * 3 / 2, span: PhysicsV1.stepTicks)
    .plot(layout.lanes[2], [steps[0]], columns: 1000)
  precondition(held.lines == [[[SIMD2(0.5, 9.80665), SIMD2(1, 9.80665)]]] && held.scale == 10)
  // A pair shares its scale.
  precondition(nine.plot(layout.lanes[7], steps, columns: 900).scale == 20)

  // The castor is a direction: no line crosses the back of the robot.
  let turning = [170.0, 179, 181, 190].enumerated().map { n, degrees in
    var step = row
    step.sequence = UInt64(n + 1)
    step.ticks = UInt64(n + 1) * PhysicsV1.stepTicks
    step.swivel = degrees * .pi / 180
    return step
  }
  let over = PhysicsWindow(end: 4 * PhysicsV1.stepTicks, span: 4 * PhysicsV1.stepTicks)
    .plot(layout.lanes[9], turning, columns: 900)
  precondition(over.lines[0].count == 2 && over.scale == 200)

  // A part the robot lacks reads nothing and draws nothing.
  var bare = row
  bare.flags = 0
  precondition(layout.lanes[9].lines[0].read(bare) == nil)
  precondition(PhysicsWindow(end: bare.ticks, span: 72_000).plot(layout.lanes[9], [bare], columns: 10).lines == [[]])
  precondition(PhysicsWindow.reading(nil, digital: false) == L.sensorValueNoSignal)
  precondition(PhysicsWindow.reading(1, digital: true) == L.physicsYes)
  precondition(PhysicsWindow.reading(-0.000_000_1, digital: false) == "0.000")

  // A peak shorter than a pixel stays while the plot moves on.
  let span: UInt64 = 120 * 72_000_000, peak = 30_001 * PhysicsV1.stepTicks
  for end in UInt64(48_000)..<48_020 {
    let samples = (end - 47_999...end).map { i in
      (i * PhysicsV1.stepTicks, i * PhysicsV1.stepTicks == peak ? 2.9 : 0.1)
    }
    let line = PhysicsWindow.envelope(samples, column: span / 900)
    precondition(line.contains { $0 == (peak, 2.9) } && line.count <= 2 * 902)
  }
  for (peak, scale) in [(0.0, 0.01), (2.36, 3), (2.89, 3), (3, 3), (17.4, 20), (9.02, 10)] {
    precondition(abs(PhysicsWindow.roundScale(peak) - scale) < 1e-9)
  }
  print("PHYSICS_PANEL_OK \(layout.lanes.count) lanes, signed pairs, preload, sub-step cursor, gaps, peaks")
}
