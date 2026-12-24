// SPDX-License-Identifier: Apache-2.0
// Turns the lidar and stands still.
#include "sweepersim_firmware.h"

static uint32_t turret;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    turret = sweepersim_need_output(robot, "lidar.duty", error);
    return &turret;
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)state, (void)in, (void)error;
    out->values[turret] = 0.7;
    return 0;
}

static void stop(void *state) { (void)state; }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "scan", NULL, "all", start, step, stop};
    return &firmware;
}
