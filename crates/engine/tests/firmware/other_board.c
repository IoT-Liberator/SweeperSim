// SPDX-License-Identifier: Apache-2.0
// Says it is for another board than the robot's.
#include "sweepersim_firmware.h"

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)robot, (void)error;
    return NULL;
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)state, (void)in, (void)out, (void)error;
    return 0;
}

static void stop(void *state) { (void)state; }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "other", "g1_mainboard", "mcu", start, step, stop};
    return &firmware;
}
