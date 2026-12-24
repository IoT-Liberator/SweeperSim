// SPDX-License-Identifier: Apache-2.0
// Sets both wheels at the first step only: outputs hold.
#include "sweepersim_firmware.h"

static uint32_t wheels[2];

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    wheels[0] = sweepersim_need_output(robot, "wheel.left.duty", error);
    wheels[1] = sweepersim_need_output(robot, "wheel.right.duty", error);
    return wheels;
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)state, (void)error;
    if (in->time_ns == 0) out->values[wheels[0]] = out->values[wheels[1]] = 0.3;
    return 0;
}

static void stop(void *state) { (void)state; }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "set once", NULL, "all", start, step, stop};
    return &firmware;
}
