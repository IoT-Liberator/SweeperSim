// SPDX-License-Identifier: Apache-2.0
// Counts its starts in a static and its steps, and drives its first output with
// a tenth of the two counts' product: 0.1 at the first step of a fresh copy.
#include <stdlib.h>
#include "sweepersim_firmware.h"

static int starts;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)robot, (void)error;
    starts++;
    return calloc(1, sizeof(int));
}

static int32_t step(void *steps, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)in, (void)error;
    int count = ++*(int *)steps;
    out->values[0] = starts * count / 10.0;
    return 0;
}

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "counter", NULL, "ap mcu", start, step, free};
    return &firmware;
}
