// SPDX-License-Identifier: Apache-2.0
import Foundation

extension SessionChecks {
  @MainActor static func checkRobotLive() {
    var newest: sweepersim_live_v1?
    let live = RobotLive()
    live.attach { newest }
    live.sample()
    precondition(live.latest == nil)

    var told = sweepersim_live_v1()
    (told.sequence, told.pulses.0) = (1, 1 << 35)
    newest = told
    live.sample()
    precondition(live.latest == told && live.latest!.pulses.0 > UInt32.max)
    told.flags = 1
    precondition(live.latest != told)
    live.attach(nil)
    live.sample()
    precondition(live.latest == nil)
    print("ROBOT_LIVE_OK newest row, and none after detach")
  }
}
