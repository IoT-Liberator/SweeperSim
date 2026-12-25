// SPDX-License-Identifier: Apache-2.0
// Turns the lidar for a second of virtual time and then lets it stand.
#include "sweepersim_firmware.h"

static uint32_t turret;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    turret = sweepersim_need_output(robot, "lidar.duty", error);
    return &turret;
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)state, (void)error;
    out->values[turret] = in->time_ns < 1000000000u ? 0.7 : 0.0;
    return 0;
}

static void stop(void *state) { (void)state; }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "scan_stops", NULL, "all", start, step, stop};
    return &firmware;
}
