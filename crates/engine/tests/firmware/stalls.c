// SPDX-License-Identifier: Apache-2.0
// Stops answering at its hundredth step: for two seconds with STALL_ONCE, else
// for good. With STALL_START it never returns from its start.
#include <stdlib.h>
#include <time.h>
#include "sweepersim_firmware.h"

// Two or three seconds, by the clock every C library has.
static void rest(void) {
    for (time_t until = time(NULL) + 3; time(NULL) < until;) {
    }
}

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)robot, (void)error;
#ifdef STALL_START
    for (;;) rest();
#endif
    return calloc(1, sizeof(int));
}

static int32_t step(void *steps, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)in, (void)out, (void)error;
    if (++*(int *)steps == 100) {
        rest();
#ifndef STALL_ONCE
        for (;;) rest();
#endif
    }
    return 0;
}

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "stalls", NULL, "all", start, step, free};
    return &firmware;
}
