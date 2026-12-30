// SPDX-License-Identifier: Apache-2.0
// Stops answering at its hundredth step: for two seconds with STALL_ONCE, else
// for good.
#include <stdlib.h>
#ifdef _WIN32
#include <windows.h>
static void rest(void) { Sleep(2000); }
#else
#include <unistd.h>
static void rest(void) { sleep(2); }
#endif
#include "sweepersim_firmware.h"

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)robot, (void)error;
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
