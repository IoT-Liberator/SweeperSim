// SPDX-License-Identifier: Apache-2.0
// The smallest useful firmware: after a press of Start, drive ahead, and back
// off in a curve for a second after a bump. The lidar turns, if there is one.
// It runs as a whole robot. src/lib.rs is the same in Rust.
#include <stdlib.h>
#include "sweepersim_firmware.h"

typedef struct {
    uint32_t start, bumper[2], wheel[2];
    int going;
    uint32_t scanner; /* the lidar's motor, or SWEEPERSIM_NOT_FOUND */
    uint64_t back_until_ns;
} Minimal;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    Minimal *minimal = calloc(1, sizeof *minimal);
    if (minimal == NULL) return NULL;
    minimal->start = sweepersim_need_input(robot, "key.start", error);
    minimal->bumper[0] = sweepersim_need_input(robot, "bumper.left", error);
    minimal->bumper[1] = sweepersim_need_input(robot, "bumper.right", error);
    minimal->wheel[0] = sweepersim_need_output(robot, "wheel.left.duty", error);
    minimal->wheel[1] = sweepersim_need_output(robot, "wheel.right.duty", error);
    minimal->scanner = sweepersim_find(robot->outputs, robot->output_count, "lidar.duty");
    return minimal; /* with a sentence in error, the robot does not start */
}

static int32_t step(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    Minimal *minimal = state;
    (void)error;
    if (minimal->scanner != SWEEPERSIM_NOT_FOUND) out->values[minimal->scanner] = 0.7;
    if (in->values[minimal->start] != 0) minimal->going = 1;
    if (!minimal->going) return 0;
    if (in->values[minimal->bumper[0]] != 0 || in->values[minimal->bumper[1]] != 0)
        minimal->back_until_ns = in->time_ns + 1000000000u;
    int back = in->time_ns < minimal->back_until_ns;
    out->values[minimal->wheel[0]] = back ? -0.3 : 0.3;
    out->values[minimal->wheel[1]] = back ? -0.1 : 0.3;
    return 0;
}

static void stop(void *state) { free(state); }

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "minimal", NULL, "all", start, step, stop};
    return &firmware;
}
