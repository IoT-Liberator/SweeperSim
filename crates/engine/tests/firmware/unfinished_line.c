// SPDX-License-Identifier: Apache-2.0
// Prints once, without a line end.
#include "sweepersim_firmware.h"

static uint32_t console;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    console = sweepersim_need_port(robot, "console", error);
    return &console;
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)state, (void)error;
    if (in->time_ns == 0) sweepersim_send(out, console, "last words", 10);
    return 0;
}

static void stop(void *state) { (void)state; }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "unfinished", NULL, "all", start, step, stop};
    return &firmware;
}
