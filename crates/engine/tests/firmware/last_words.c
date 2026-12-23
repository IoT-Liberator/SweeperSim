// SPDX-License-Identifier: Apache-2.0
// Says why, and ends the run in the same step.
#include <stdio.h>
#include "sweepersim_firmware.h"

static uint32_t console;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    console = sweepersim_need_port(robot, "console", error);
    return &console;
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)state, (void)in;
    sweepersim_send(out, console, "last words\nand then", 19);
    snprintf(error, SWEEPERSIM_ERROR_BYTES, "giving up");
    return 1;
}

static void stop(void *state) { (void)state; }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "last words", NULL, "all", start, step, stop};
    return &firmware;
}
