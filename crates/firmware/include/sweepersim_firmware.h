/* SPDX-License-Identifier: Apache-2.0 */
/* SweeperSim firmware interface, version 1.
 *
 * Firmware for a simulated robot is a dynamic library that exports one
 * function, sweepersim_firmware(). SweeperSim loads it for one processor of
 * the robot and calls start once, step for every millisecond of simulated
 * time, and stop once.
 *
 * The robot lists what this processor has: figures (fixed numbers), inputs,
 * outputs and serial ports, each with a name. Look names up in start, keep the
 * indices, use them in step. docs/firmware-names.md says what each one means.
 *
 * Time stands still inside a step: never wait there. A loop that waits for the
 * clock or for a byte never ends; return, and look again in the next step.
 *
 * SI units, radians. Body frame: origin on the floor below the middle of the
 * wheel axle, +X forward, +Y left, +Z up, angles counterclockwise. */
#ifndef SWEEPERSIM_FIRMWARE_H
#define SWEEPERSIM_FIRMWARE_H
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#if defined(_WIN32)
#define SWEEPERSIM_EXPORT __declspec(dllexport)
#else
#define SWEEPERSIM_EXPORT __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define SWEEPERSIM_FIRMWARE_VERSION 1u
#define SWEEPERSIM_ERROR_BYTES 256
#define SWEEPERSIM_NOT_FOUND UINT32_MAX

/* SweeperSimSignal.flags: SweeperSimStepInput.changes also gives the exact
 * time of every change of this input. */
#define SWEEPERSIM_TIMED 1u

/* Structures with `size` grow at the end. Before using a field that came later
 * than version 1 of this header, ask SWEEPERSIM_HAS(robot, field). The others
 * (figure, ray, change, received, send) never change. */
#define SWEEPERSIM_HAS(pointer, field) \
    ((size_t)((const char *)(&(pointer)->field + 1) - (const char *)(pointer)) <= (pointer)->size)

/* A fixed number, such as "wheel.track", 0.239, "m". */
typedef struct {
    const char *name;
    const char *unit;
    double value;
} SweeperSimFigure;

/* One input or output. Its value is a double: what stands at the pin or in the
 * register, such as a converter code. value * scale + offset is in `unit`.
 * Where that relation is not linear the unit is "count". A switch has the unit
 * "bool", 0 or 1. An output is always in its unit (scale 1, offset 0). */
typedef struct {
    uint32_t size;          /* bytes of this structure */
    uint32_t flags;         /* ignore bits you do not know */
    const char *name;       /* "wheel.left.pulses" */
    const char *unit;       /* "m/s^2", "A", "Hz", "count", "bool", "1" (a share) */
    double min, max;        /* of the value; an output outside them ends the run */
    double scale, offset;
    double pose[6];         /* x y z roll pitch yaw; a sensor looks along its own
                               +X. NaN: the robot's description gives no place */
} SweeperSimSignal;

/* What start is given. It stays valid until stop returns. */
typedef struct {
    uint32_t size;          /* bytes of this structure */
    uint32_t storage_bytes;
    const char *name;       /* the robot's name, to show, not to decide by */
    const char *board;      /* the board's name; "" if the description has none */
    const char *processor;  /* as in the description, or "all": see below */
    uint64_t step_ns;       /* simulated time from one step to the next */
    uint64_t seed;          /* the session's, for firmware that needs chance */
    uint32_t figure_count, input_count, output_count, port_count;
    const SweeperSimFigure *figures;
    const SweeperSimSignal *const *inputs;
    const SweeperSimSignal *const *outputs;
    const char *const *ports;   /* named after what is at the other end: a
                                   processor or a device. All have "console" */
    uint8_t *storage;       /* the processor's flash: zero in a new session, kept
                               when the robot restarts. Write it at any time
                               between start and stop */
} SweeperSimRobot;

/* One lidar measurement. Where it hit, in the body frame at time_ns, with the
 * figures of the lidar:
 *   x = lidar.x - lens_offset * cos(angle + lens_angle) + metres * cos(angle)
 *   y = lidar.y - lens_offset * sin(angle + lens_angle) + metres * sin(angle) */
typedef struct {
    uint64_t time_ns;
    uint32_t bin;           /* 0 to lidar.rays_per_turn - 1, clockwise */
    uint32_t scanner;       /* 0; several scanners count in the description's order */
    double metres;          /* from the lens; 0: nothing in range came back */
    double angle;           /* of the beam, counterclockwise from straight ahead,
                               so it falls as bin grows; not wrapped */
} SweeperSimRay;

/* An input marked SWEEPERSIM_TIMED took a new value. */
typedef struct {
    uint64_t time_ns;
    uint32_t input;         /* index in SweeperSimRobot.inputs */
    uint32_t reserved;      /* 0 */
    double value;
} SweeperSimChange;

/* What arrived since the last step. Bytes you do not take now are lost. */
typedef struct {
    const uint8_t *bytes;
    uint32_t count;
    uint32_t reserved;      /* 0 */
} SweeperSimReceived;

/* What you send in one step to one port travels as one burst, at the port's
 * speed, and arrives byte by byte. A port to a processor or device holds 16 KiB
 * on its way; console takes 1 MiB in every step. */
typedef struct {
    uint8_t *bytes;         /* put what you send here */
    uint32_t capacity;      /* what the port takes in this step */
    uint32_t count;         /* 0 at every step; set what you wrote */
} SweeperSimSend;

/* Valid during the call only. */
typedef struct {
    uint32_t size;          /* bytes of this structure */
    uint32_t ray_count, change_count;
    uint32_t reserved;      /* 0 */
    uint64_t time_ns;       /* of the start of this step; the first is 0 */
    const double *values;               /* one for each input, at time_ns */
    const SweeperSimRay *rays;          /* taken since the last step, in order */
    const SweeperSimChange *changes;    /* the same */
    const SweeperSimReceived *received; /* one for each port */
} SweeperSimStepInput;

/* Valid during the call only. */
typedef struct {
    uint32_t size;          /* bytes of this structure */
    uint32_t reserved;      /* leave 0 */
    double *values;         /* one for each output, 0 at first. Each keeps its
                               value until you change it, like a register.
                               While a fault halts the processor all are 0 */
    SweeperSimSend *send;   /* one for each port */
} SweeperSimStepOutput;

/* What the library is. It must stay valid while the library is loaded. In every
 * version of this interface it begins with size and version. */
typedef struct {
    uint32_t size;          /* sizeof(SweeperSimFirmware) */
    uint32_t version;       /* SWEEPERSIM_FIRMWARE_VERSION */
    const char *name;       /* shown to people: "my-firmware 1.2" */
    const char *boards;     /* boards it is for, separated by spaces: a library for
                               another board is refused. NULL: any board */
    const char *processors; /* processors it can be, separated by spaces: "ap mcu".
                               "all": it is the whole robot in one library and has
                               the inputs and outputs of every processor; on a
                               robot with one processor, that is this one */

    /* The processor powers up. Returns your state. NULL, or any text in
     * error, refuses to start. error is empty at every call and holds UTF-8. */
    void *(*start)(const SweeperSimRobot *robot, char error[SWEEPERSIM_ERROR_BYTES]);
    /* 0: go on. 1: end the run, with the reason in error. No other value. */
    int32_t (*step)(void *state, const SweeperSimStepInput *in, SweeperSimStepOutput *out,
                    char error[SWEEPERSIM_ERROR_BYTES]);
    /* Once for every start that did not return NULL. */
    void (*stop)(void *state);
} SweeperSimFirmware;

/* The one function a firmware library exports.
 *
 * All calls come from one thread and never overlap. Static variables start
 * fresh at every start and are never shared with another processor, even when
 * both use the same file. Threads of your own may run only while step runs and
 * must have ended when stop returns. Never let an exception or panic out.
 *
 * A library is loaded on the thread that then calls it, so what runs at load
 * time (static initialisers, DllMain) runs there too. SweeperSim also loads one
 * only to ask what it is, and then calls sweepersim_firmware alone: neither
 * loading nor that function may count on a start.
 *
 * The library must be complete in one file: beside it only the system's own
 * libraries are found. C++ on Linux: build with -fno-gnu-unique. */
SWEEPERSIM_EXPORT const SweeperSimFirmware *sweepersim_firmware(void);

/* Used by the need functions below. */
static inline void sweepersim_missing(const SweeperSimRobot *robot, const char *kind,
                                      const char *name, char *error) {
    if (error[0] == 0)
        snprintf(error, SWEEPERSIM_ERROR_BYTES, "processor %s of this robot has no %s %s",
                 robot->processor, kind, name);
}

/* For a name the firmware can do without: its index, or SWEEPERSIM_NOT_FOUND. */
static inline uint32_t sweepersim_find(const SweeperSimSignal *const *list,
                                       uint32_t count, const char *name) {
    for (uint32_t i = 0; i < count; i++)
        if (strcmp(list[i]->name, name) == 0) return i;
    return SWEEPERSIM_NOT_FOUND;
}

static inline uint32_t sweepersim_find_port(const SweeperSimRobot *robot, const char *name) {
    for (uint32_t i = 0; i < robot->port_count; i++)
        if (strcmp(robot->ports[i], name) == 0) return i;
    return SWEEPERSIM_NOT_FOUND;
}

/* The figure, or NULL. */
static inline const SweeperSimFigure *sweepersim_find_figure(const SweeperSimRobot *robot,
                                                            const char *name) {
    for (uint32_t i = 0; i < robot->figure_count; i++)
        if (strcmp(robot->figures[i].name, name) == 0) return &robot->figures[i];
    return NULL;
}

/* For start: names the firmware cannot do without. If the robot lacks one, error
 * says which, and the robot does not start even if you go on. */
static inline uint32_t sweepersim_need_input(const SweeperSimRobot *robot, const char *name,
                                             char *error) {
    uint32_t i = sweepersim_find(robot->inputs, robot->input_count, name);
    if (i == SWEEPERSIM_NOT_FOUND) sweepersim_missing(robot, "input", name, error);
    return i;
}

static inline uint32_t sweepersim_need_output(const SweeperSimRobot *robot, const char *name,
                                              char *error) {
    uint32_t i = sweepersim_find(robot->outputs, robot->output_count, name);
    if (i == SWEEPERSIM_NOT_FOUND) sweepersim_missing(robot, "output", name, error);
    return i;
}

static inline uint32_t sweepersim_need_port(const SweeperSimRobot *robot, const char *name,
                                            char *error) {
    uint32_t i = sweepersim_find_port(robot, name);
    if (i == SWEEPERSIM_NOT_FOUND) sweepersim_missing(robot, "port", name, error);
    return i;
}

static inline double sweepersim_need_figure(const SweeperSimRobot *robot, const char *name,
                                            char *error) {
    const SweeperSimFigure *figure = sweepersim_find_figure(robot, name);
    if (figure == NULL) sweepersim_missing(robot, "figure", name, error);
    return figure != NULL ? figure->value : NAN;
}

/* An input in its unit; NaN for SWEEPERSIM_NOT_FOUND. */
static inline double sweepersim_read(const SweeperSimRobot *robot, const SweeperSimStepInput *in,
                                     uint32_t input) {
    if (input >= robot->input_count) return NAN;
    const SweeperSimSignal *signal = robot->inputs[input];
    return in->values[input] * signal->scale + signal->offset;
}

/* Sends as many of the bytes as the port still takes; returns how many, 0 for
 * SWEEPERSIM_NOT_FOUND. */
static inline uint32_t sweepersim_send(SweeperSimStepOutput *out, uint32_t port,
                                       const void *bytes, uint32_t count) {
    if (port == SWEEPERSIM_NOT_FOUND) return 0;
    SweeperSimSend *send = &out->send[port];
    uint32_t room = send->capacity - send->count;
    if (count > room) count = room;
    if (count != 0) memcpy(send->bytes + send->count, bytes, count);
    send->count += count;
    return count;
}

#ifdef __cplusplus
}
#endif
#endif
