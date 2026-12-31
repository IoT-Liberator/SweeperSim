/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_VIEW_V1_H
#define SWEEPERSIM_VIEW_V1_H
#include <stdint.h>

#ifndef SWEEPERSIM_PHYSICS_V1_DEFINED
#define SWEEPERSIM_PHYSICS_V1_DEFINED
typedef struct {
    uint32_t abi,size,run,epoch;
    uint64_t sequence,ticks;
    double roll,pitch,accel[3],yaw_rate,suspension[2],compression[2];
    double angle[2],speed[2],rim[2],load[2],swivel,roller,bumper,cap,head,rpm;
    uint32_t flags,model;
} SweeperSimPhysicsV1;
#endif
#include "view-rig.h"
#include "view-trace.h"
#include "view-bench.h"
#include "view-signals.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t abi,size,count,model;
    uint64_t first_tick,last_tick,dropped,sequence;
    double brush_seconds[2]; /* main and side: how long the motor was driven */
} SweeperSimViewStatsV1;

/* One handle per session on its own UI thread. All inputs are borrowed.
 * Write sizeof(element) to the first output element's size before each call.
 * Return -1 on invalid input, -2 on internal failure, 0 on success except
 * for queries documented as returning counts. Times are the engine's 72 MHz ticks. */
void *sweepersim_native_view_create_v1(void);
void sweepersim_native_view_free_v1(void *);
int32_t sweepersim_native_view_reset_v1(void *);
int32_t sweepersim_native_view_push_v1(void *, const SweeperSimPhysicsV1 *, uint32_t count, uint64_t dropped);
int32_t sweepersim_native_view_stats_v1(void *, SweeperSimViewStatsV1 *);
/* Inclusive. Returns count, preserving both endpoints if capacity allows. */
int32_t sweepersim_native_view_history_v1(void *, uint64_t start, uint64_t end, SweeperSimPhysicsV1 *, uint32_t capacity);
/* Return 0 if empty or 1 for the last sample at or before tick, clamped to history. */
int32_t sweepersim_native_view_cursor_v1(void *, uint64_t tick, SweeperSimPhysicsV1 *);
/* Main and side. */
int32_t sweepersim_native_view_brush_time_v1(void *, uint64_t tick, double seconds[2]);

typedef struct {
    uint64_t tick,ap;
    double gain;
    int16_t x,y,z;
    uint8_t addr,meta;
} SweeperSimViewCompassV1;
typedef struct {
    uint32_t abi,size,epoch,flags,count,available;
    uint64_t tick;
    float values[18];
    SweeperSimViewCompassV1 compass[2];
} SweeperSimViewElectricalV1;
/* The electrical channels of a recording: feed its telemetry file in order, in
 * pieces of any size; the latest of each channel is read. -1 on a stream that
 * is not one. */
int32_t sweepersim_native_view_telemetry_v1(void *, const uint8_t *bytes, uint32_t len);
int32_t sweepersim_native_view_electrical_v1(void *, SweeperSimViewElectricalV1 *);

/* The robot was at this pose at `seconds` of engine time: the brushes whose
 * motors are driven then mark the floor. A view made here paints the brushes of
 * the built-in robot that the steps' `model` names, and none for 0. */
int32_t sweepersim_native_view_observe_3d_v1(void *, double seconds, double x_m, double y_m, double yaw,
    double floor_plus_z, double roll, double pitch);
typedef struct {
    uint32_t abi,size;
    uint64_t revision,first,end;
} SweeperSimViewRangeV1;
/* Bits of a mark's join, and the most blades it holds the tips of. */
#define SWEEPERSIM_SWEEP_MAIN 1u /* the main brush's band a-b */
#define SWEEPERSIM_SWEEP_SIDE 2u /* the side brush's arcs to the tips */
#define SWEEPERSIM_BLADES 6u
typedef struct {
    uint32_t abi,size;
    uint64_t tick;
    float ax,ay,az,bx,by,bz;
    float tips[SWEEPERSIM_BLADES][3]; /* where each blade of the side brush ends */
    uint32_t blades;  /* how many of them are set */
    uint32_t join;    /* what reaches from the mark before: SWEEPERSIM_SWEEP_* */
} SweeperSimViewSweep3V1;
/* Absolute offsets in [first,end). A changed revision invalidates cached offsets.
 * Pass NULL, 0 to query the range. Copy begins at max(first, offset). */
int32_t sweepersim_native_view_sweeps_v1(void *, uint64_t tick, uint32_t side, uint64_t offset,
    SweeperSimViewSweep3V1 *out, uint32_t capacity, SweeperSimViewRangeV1 *info);
typedef struct {
    uint32_t abi,size,width,height;
    double cell,scanner;
} SweeperSimViewScanV1;
/* Dimensions query with NULL,0. Count on success. Unknown 0, wall 1, floor 2. */
int32_t sweepersim_native_view_scan_v1(const char *mesh_path, uint32_t width, uint32_t height,
    double cell, const char *grid, double scanner_m, SweeperSimViewScanV1 *info, uint8_t *cells, uint32_t capacity);

#ifdef __cplusplus
}
#endif
#endif
