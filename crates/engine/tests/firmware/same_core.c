// SPDX-License-Identifier: Apache-2.0
// One controller behind two interfaces, to show that both give the same run:
// built as it is, it speaks the software-in-the-loop interface; with
// -DFIRMWARE, the firmware interface. It folds every value both carry into a
// hash, prints that each simulated second, and drives by what it is given.
// Goes with the software-in-the-loop interface.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// What a processor is given in one step, in neither interface's terms.
typedef struct {
    uint64_t time_ms, pulses[2];
    int bumper[2], hanging[2], cliff[4], key[3], cap, bin, present, pilot, charging;
    int gyro[3], accel[3], ir[3], cliff_code[4], wall_code, battery[3], fan_tach;
    double current[2], adapter_v, adapter_a;
} World;

typedef struct {
    double wheel[2], brush, fan, lidar, gate, amps, led;
} Drive;

typedef struct {
    int motion, navigating;
    uint64_t hash, back_until;
    unsigned char message[8];
    unsigned got;
} Core;

static void fold(Core *core, const void *data, size_t size) {
    for (size_t i = 0; i < size; i++)
        core->hash = (core->hash ^ ((const unsigned char *)data)[i]) * 1099511628211u;
}

// A ray and an edge of a receiver, as they are.
static void fold_ray(Core *core, uint64_t time_ns, uint32_t bin, double metres) {
    fold(core, &time_ns, sizeof time_ns);
    fold(core, &bin, sizeof bin);
    fold(core, &metres, sizeof metres);
}

static void fold_edge(Core *core, uint64_t time_ns, uint32_t receiver, uint32_t level) {
    fold(core, &time_ns, sizeof time_ns);
    fold(core, &receiver, sizeof receiver);
    fold(core, &level, sizeof level);
}

// Bytes from the other processor: messages of 8, folded as each completes.
static void take(Core *core, const unsigned char *bytes, size_t count) {
    for (size_t i = 0; i < count; i++) {
        core->message[core->got++] = bytes[i];
        if (core->got == sizeof core->message) {
            fold(core, core->message, sizeof core->message);
            core->got = 0;
        }
    }
}

// The step: what to drive, and the message to send, if any.
static int decide(Core *core, const World *world, Drive *drive, unsigned char message[8]) {
    memset(drive, 0, sizeof *drive);
    if (core->motion) {
        fold(core, world, sizeof *world);
        if (world->bumper[0] || world->bumper[1]) core->back_until = world->time_ms + 700;
        int back = world->time_ms < core->back_until;
        drive->wheel[0] = back ? -0.3 : 0.25;
        drive->wheel[1] = back ? -0.1 : 0.25;
        drive->brush = 0.5;
        drive->fan = 0.4;
        drive->led = 0.2;
        drive->gate = world->present;
        drive->amps = world->present ? 1.0 : 0.0;
    }
    if (core->navigating) drive->lidar = 0.7;
    if (world->time_ms % 1000 == 999)
        fprintf(stderr, "hash %s %llu %016llx\n", core->motion ? "motion" : "navigating",
                (unsigned long long)(world->time_ms / 1000), (unsigned long long)core->hash);
    if (world->time_ms % 100 != (core->motion ? 0 : 50) || (core->motion && core->navigating)) return 0;
    memcpy(message, &world->time_ms, 8);
    return 1;
}

static Core *create(int motion, int navigating) {
    Core *core = calloc(1, sizeof *core);
    if (core != NULL) *core = (Core){.motion = motion, .navigating = navigating, .hash = 14695981039346656037u};
    return core;
}

#ifdef FIRMWARE
#include "sweepersim_firmware.h"

static const char *const INPUTS[] = {
    "wheel.left.pulses", "wheel.right.pulses", "bumper.left", "bumper.right",
    "wheel.left.hanging", "wheel.right.hanging", "cliff_front_left.drop", "cliff_front_right.drop",
    "cliff_side_left.drop", "cliff_side_right.drop", "key.start", "key.dock", "key.spot",
    "cap.pressed", "bin.removed", "dock.present", "dock.pilot", "charger.charging",
    "imu.gyro.x", "imu.gyro.y", "imu.gyro.z", "imu.accel.x", "imu.accel.y", "imu.accel.z",
    "dock_ir.left.level", "dock_ir.top.level", "dock_ir.right.level",
    "cliff_front_left.code", "cliff_front_right.code", "cliff_side_left.code",
    "cliff_side_right.code", "wall_follow.code", "battery.voltage", "battery.current",
    "battery.temperature", "fan.tach", "wheel.left.current", "wheel.right.current",
    "adapter.voltage", "adapter.current"};
enum { INPUT_COUNT = sizeof INPUTS / sizeof *INPUTS };
static const char *const OUTPUTS[] = {"wheel.left.duty", "wheel.right.duty", "main_brush.duty",
                                      "fan.duty", "lidar.duty", "charger.gate", "charger.current",
                                      "led.0"};

typedef struct {
    Core *core;
    uint32_t input[INPUT_COUNT], output[8], peer;
} State;

static void *start(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]) {
    (void)error;
    State *state = calloc(1, sizeof *state);
    if (state == NULL) return NULL;
    int motion = strcmp(robot->processor, "mcu") == 0, alone = robot->port_count == 1;
    state->core = create(motion || alone, !motion || alone);
    for (int i = 0; i < INPUT_COUNT; i++)
        state->input[i] = sweepersim_find(robot->inputs, robot->input_count, INPUTS[i]);
    for (int i = 0; i < 8; i++)
        state->output[i] = sweepersim_find(robot->outputs, robot->output_count, OUTPUTS[i]);
    state->peer = sweepersim_find_port(robot, motion ? "ap" : "mcu");
    return state;
}

static int32_t step(void *memory, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]) {
    State *state = memory;
    Core *core = state->core;
    (void)error;
    World w;
    memset(&w, 0, sizeof w);
    w.time_ms = in->time_ns / 1000000;
    double v[INPUT_COUNT];
    for (int i = 0; i < INPUT_COUNT; i++)
        v[i] = state->input[i] == SWEEPERSIM_NOT_FOUND ? 0 : in->values[state->input[i]];
    if (core->motion) {
        int n = 0;
        for (int i = 0; i < 2; i++) w.pulses[i] = (uint64_t)v[n++];
        for (int i = 0; i < 2; i++) w.bumper[i] = (int)v[n++];
        for (int i = 0; i < 2; i++) w.hanging[i] = (int)v[n++];
        for (int i = 0; i < 4; i++) w.cliff[i] = (int)v[n++];
        for (int i = 0; i < 3; i++) w.key[i] = (int)v[n++];
        w.cap = (int)v[n++], w.bin = (int)v[n++], w.present = (int)v[n++];
        w.pilot = (int)v[n++], w.charging = (int)v[n++];
        for (int i = 0; i < 3; i++) w.gyro[i] = (int)v[n++];
        for (int i = 0; i < 3; i++) w.accel[i] = (int)v[n++];
        // A robot without receivers reads them as idle in the other interface.
        for (int i = 0; i < 3; i++, n++)
            w.ir[i] = state->input[n] == SWEEPERSIM_NOT_FOUND ? 1 : (int)v[n];
        for (int i = 0; i < 4; i++) w.cliff_code[i] = (int)v[n++];
        w.wall_code = (int)v[n++];
        for (int i = 0; i < 3; i++) w.battery[i] = (int)v[n++];
        w.fan_tach = (int)v[n++];
        for (int i = 0; i < 2; i++) w.current[i] = v[n++];
        w.adapter_v = v[n++], w.adapter_a = v[n++];
        for (uint32_t i = 0; i < in->change_count; i++) {
            const SweeperSimChange *c = &in->changes[i];
            for (uint32_t r = 0; r < 3; r++)
                if (c->input == state->input[24 + r]) fold_edge(core, c->time_ns, r, (uint32_t)c->value);
        }
    }
    if (core->navigating)
        for (uint32_t i = 0; i < in->ray_count; i++) fold_ray(core, in->rays[i].time_ns, in->rays[i].bin, in->rays[i].metres);
    if (state->peer != SWEEPERSIM_NOT_FOUND)
        take(core, in->received[state->peer].bytes, in->received[state->peer].count);
    Drive d;
    unsigned char message[8];
    if (decide(core, &w, &d, message) && state->peer != SWEEPERSIM_NOT_FOUND)
        sweepersim_send(out, state->peer, message, sizeof message);
    const double values[8] = {d.wheel[0], d.wheel[1], d.brush, d.fan, d.lidar, d.gate, d.amps, d.led};
    for (int i = 0; i < 8; i++)
        if (state->output[i] != SWEEPERSIM_NOT_FOUND) out->values[state->output[i]] = values[i];
    return 0;
}

static void stop(void *state) {
    free(((State *)state)->core);
    free(state);
}

SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void) {
    static const SweeperSimFirmware firmware = {
        sizeof firmware, SWEEPERSIM_FIRMWARE_VERSION, "same core", NULL, "ap mcu", start, step, stop};
    return &firmware;
}

#else
#include "sil.h"
#if defined(_WIN32)
#define EXPORT __declspec(dllexport)
#else
#define EXPORT __attribute__((visibility("default")))
#endif

EXPORT void *sweepersim_sil_v2_create(const SweeperSimSilConfig *config) {
    return create(config->role != 2, config->role != 1);
}

EXPORT int32_t sweepersim_sil_v2_step(void *memory, const SweeperSimSilInput *in, SweeperSimSilOutput *out) {
    Core *core = memory;
    const SweeperSimSilSensors *s = &in->sensors;
    const SweeperSimSilBoard *b = &in->board;
    World w;
    memset(&w, 0, sizeof w);
    w.time_ms = s->tick / 72000;
    // A strict navigating processor has no tick either.
    static uint64_t steps;
    if (!core->motion) w.time_ms = steps++;
    if (core->motion) {
        for (int i = 0; i < 2; i++) w.pulses[i] = s->pulses[i], w.bumper[i] = s->bumper >> i & 1;
        w.hanging[0] = (b->flags & SWEEPERSIM_SIL_WHEEL_DROP_LEFT) != 0;
        w.hanging[1] = (b->flags & SWEEPERSIM_SIL_WHEEL_DROP_RIGHT) != 0;
        for (int i = 0; i < 4; i++) w.cliff[i] = s->cliff >> i & 1, w.cliff_code[i] = b->cliff_adc[i];
        for (int i = 0; i < 3; i++) {
            w.key[i] = s->keys >> i & 1, w.gyro[i] = s->raw_gyro[i], w.accel[i] = s->raw_accel[i];
            w.ir[i] = b->ir_levels >> i & 1, w.battery[i] = b->battery_adc[i];
        }
        w.cap = s->lds_bumper || (b->flags & SWEEPERSIM_SIL_CAP_PRESSED);
        w.bin = (b->flags & SWEEPERSIM_SIL_BIN_REMOVED) != 0;
        w.present = (b->flags & SWEEPERSIM_SIL_DOCK_PRESENT) != 0;
        w.pilot = (b->flags & SWEEPERSIM_SIL_DOCK_PILOT) != 0;
        w.charging = (b->flags & SWEEPERSIM_SIL_CHARGING) != 0;
        w.wall_code = b->wall_adc, w.fan_tach = (int)b->fan_tach_hz;
        w.current[0] = b->wheel_current_a[0], w.current[1] = b->wheel_current_a[1];
        w.adapter_v = b->adapter_v, w.adapter_a = b->adapter_a;
        // Only what the robot has in both: see the test.
        if (getenv("SAME_CORE_NO_CODES")) memset(w.cliff_code, 0, sizeof w.cliff_code), w.wall_code = 0;
        for (uint32_t i = 0; i < b->edge_count; i++)
            fold_edge(core, b->ir_edges[i].tick * 125 / 9, b->ir_edges[i].receiver, b->ir_edges[i].level);
    }
    if (core->navigating)
        for (uint32_t i = 0; i < s->ray_count; i++) fold_ray(core, s->rays[i].tick * 125 / 9, s->rays[i].bin, s->rays[i].metres);
    for (uint32_t i = 0; i < in->rx_count; i++) take(core, in->rx[i].data, in->rx[i].len);
    Drive d;
    unsigned char message[8];
    if (decide(core, &w, &d, message) && (in->flags & SWEEPERSIM_SIL_LINK)) {
        out->tx_count = 1;
        out->tx[0].len = sizeof message;
        memcpy(out->tx[0].data, message, sizeof message);
    }
    if (core->motion) {
        out->result.flags = 1;
        out->result.duty[0] = d.wheel[0], out->result.duty[1] = d.wheel[1];
    }
    out->outputs.flags = d.gate != 0 ? SWEEPERSIM_SIL_CHARGE_ENABLE : 0;
    out->outputs.main_brush = d.brush, out->outputs.fan = d.fan, out->outputs.scanner = d.lidar;
    out->outputs.charge_current_a = d.amps, out->outputs.led[0] = d.led;
    return 0;
}

EXPORT void sweepersim_sil_v2_destroy(void *core) { free(core); }
#endif
