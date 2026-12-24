// SPDX-License-Identifier: Apache-2.0
// The motion processor sends 300 bytes once; the other one says on its console
// when it has them all.
#include <stdlib.h>
#include "sweepersim_firmware.h"

typedef struct {
    int motion;
    uint32_t console, peer, got;
} Talk;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    Talk *talk = calloc(1, sizeof *talk);
    if (talk == NULL) return NULL;
    talk->motion = strcmp(robot->processor, "mcu") == 0;
    talk->console = sweepersim_need_port(robot, "console", error);
    talk->peer = sweepersim_need_port(robot, talk->motion ? "ap" : "mcu", error);
    return talk;
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    Talk *talk = state;
    (void)error;
    if (talk->motion) {
        static const char bytes[300];
        if (in->time_ns == 0) sweepersim_send(out, talk->peer, bytes, sizeof bytes);
        return 0;
    }
    uint32_t before = talk->got;
    talk->got += in->received[talk->peer].count;
    if (before < 300 && talk->got == 300) {
        static const char said[] = "@phase 300 bytes from mcu\n";
        sweepersim_send(out, talk->console, said, sizeof said - 1);
    }
    return 0;
}

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "talk", NULL, "ap mcu", start, step, free};
    return &firmware;
}
