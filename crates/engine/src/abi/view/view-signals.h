/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_VIEW_SIGNALS_V1_H
#define SWEEPERSIM_VIEW_SIGNALS_V1_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Supplement to the unchanged 184-byte RobotLiveV1. The input must be
   a valid ABI 1 row. Initialize out->size. No history or global state.
   Presence codes below distinguish absent, unknown and measured states. */
typedef struct {
    uint32_t abi,size,sil,lidar;  /* lidar 0 absent, 1 stationary, 2 rotating */
    uint64_t rays;
    uint32_t imu,imuHz;           /* gyro and acceleration valid only if imu */
    double gyro[3],accel[3];      /* rad/s and m/s^2, XYZ */
    uint32_t wall,wallSelected;   /* wall 0 absent, 1 pending, 2 valid */
    uint32_t cliffAdc,cliff[4];   /* 0 absent, 1 pending, 2 floor, 3 drop */
    uint32_t bumper[2],wheel[2];  /* closed switches, wheel 0 still 1 forward 2 reverse */
    uint32_t ir,masks[3],sectors[3][4]; /* L/T/R, each inner L/R then outer L/R */
    uint32_t seated,pilot,rated,charging; /* each 0 unknown, 1 no, 2 yes */
} SweeperSimViewSignalsV1;
int32_t sweepersim_native_view_signals_v1(const void *robotLiveV1,SweeperSimViewSignalsV1 *out);

/* New live flags use only spare bits. If bit 13 is clear all four dock
   observations are unknown. Otherwise bit 14 = both pad contacts,
   15 = pilot present, 28 = rated-voltage detector, 29 = positive cell
   current. These are physical model readings, independent of beacon masks
   and of navigation state codes. A full pack can be seated but not charging. */

/* On a view handle, consume an accepted command once. 0 reads state only.
   1 toggles Start, 2 requests Dock, 3 Spot, 4 scheduled Start (same codes
   as stream.brush). For board control use only the acknowledged stream
   code. For SIL pass the corresponding code after a successful enqueue.
   Returns 0 or 1 for the request state, negative error. This state is an
   estimate for rendering, never an assertion that the motor is energized. */
int32_t sweepersim_native_view_clean_command_v1(void *view,uint32_t command);

#ifdef __cplusplus
}
#endif
#endif
