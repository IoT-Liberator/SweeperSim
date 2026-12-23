/* SPDX-License-Identifier: Apache-2.0 */
/* SweeperSim register library interface, version 1.
 *
 * A register library takes the place of one processor's firmware on an emulated
 * chip: it reads and writes that chip's registers itself, so it is the way to
 * test I2C or SPI drivers. Firmware that wants sensor values and motor duties
 * instead uses sweepersim_firmware.h. The library exports the four functions
 * below. The simulator owns the clock and the chip's peripherals. */
#ifndef SWEEPERSIM_REGISTERS_H
#define SWEEPERSIM_REGISTERS_H
#include "sweepersim_firmware.h" /* for SWEEPERSIM_EXPORT */

#ifdef __cplusplus
extern "C" {
#endif

#define SWEEPERSIM_REGISTER_BUS_VERSION 1u
/* What the step function returns once the library is ready. */
#define SWEEPERSIM_REGISTER_LIBRARY_READY 1

/* The boards, */
#define SWEEPERSIM_PROFILE_S50 1u
/* and the processors on them. */
#define SWEEPERSIM_ROLE_MCU 1u
#define SWEEPERSIM_ROLE_AP 2u
#define SWEEPERSIM_ROLE_DIRECT_AP 3u /* navigating, and wired to the motors itself */

/* The window into one processor's memory map for one step. Never keep it, call
 * it from two threads at once, or let an exception or panic cross it. Addresses
 * are those the processor sees; width is 1, 2 or 4 bytes. read and write return
 * 0 on success; any error ends the session. */
typedef struct {
    uint32_t version;       /* SWEEPERSIM_REGISTER_BUS_VERSION */
    uint32_t size;          /* bytes of this structure */
    uint32_t profile, role; /* which processor this is */
    uint32_t hz;            /* of this processor's clock */
    uint32_t budget;        /* clock cycles this step covers */
    uint64_t ticks;         /* of the clock, at the start of this step */
    void *context;          /* give it to read and write */
    int32_t (*read)(void *context, uint32_t address, uint32_t width, uint32_t *value);
    int32_t (*write)(void *context, uint32_t address, uint32_t width, uint32_t value);
} SweeperSimRegisterBus;

/* 1 if the library can be this processor, else 0. */
SWEEPERSIM_EXPORT uint32_t sweepersim_register_library_v1_supports(uint32_t profile, uint32_t role);
/* The processor powers up: returns your state, or NULL. A board reset destroys
 * it and creates a new one. */
SWEEPERSIM_EXPORT void *sweepersim_register_library_v1_create(uint32_t profile, uint32_t role);
/* Advances [ticks, ticks + budget). Returns 0 while starting up,
 * SWEEPERSIM_REGISTER_LIBRARY_READY when ready, or a negative error. */
SWEEPERSIM_EXPORT int32_t sweepersim_register_library_v1_step(void *state,
                                                              const SweeperSimRegisterBus *bus);
/* On the same thread as step. */
SWEEPERSIM_EXPORT void sweepersim_register_library_v1_destroy(void *state);

#ifdef __cplusplus
}
#endif
#endif
