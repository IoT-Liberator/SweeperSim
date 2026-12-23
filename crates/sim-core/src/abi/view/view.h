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
#include "view-stream.h"
#include "view-bench.h"
#include "view-signals.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t abi,size,count,model;
    uint64_t first_tick,last_tick,dropped,sequence;
    double brush_seconds;
} SweeperSimViewStatsV1;

typedef struct {
    uint32_t abi,size,state,flags,x,y,width,height,route_count,pair_count;
    uint64_t grid_revision;
    double x_mm,y_mm,yaw,angle,tx,ty,rms,peak;
} SweeperSimViewMapV1;

typedef struct {
    uint32_t abi,size;
    float ax,ay,bx,by,tip_x,tip_y;
    uint32_t join,reserved;
} SweeperSimViewSweepV1;

typedef struct {
    uint64_t tick,ap;
    double gain;
    int16_t x,y,z;
    uint8_t addr,meta;
} SweeperSimViewCompassV1;

typedef struct {
    uint32_t abi,size,epoch,flags,power_count,available;
    uint64_t power_tick;
    float values[18];
    SweeperSimViewCompassV1 compass[2];
} SweeperSimViewElectricalV1;

/* One handle per session on its own UI thread. All inputs are borrowed.
 * Write sizeof(element) to the first output element's size before each call.
 * Return -1 on invalid input, -2 on internal failure, 0 on success except
 * for queries documented as returning counts. Times are 72 MHz MCU ticks. */
void *sweepersim_native_view_create_v1(void);
void sweepersim_native_view_free_v1(void *);
int32_t sweepersim_native_view_reset_v1(void *);
int32_t sweepersim_native_view_push_v1(void *, const SweeperSimPhysicsV1 *, uint32_t count, uint64_t dropped);
int32_t sweepersim_native_view_stats_v1(void *, SweeperSimViewStatsV1 *);
int32_t sweepersim_native_view_cleaning_v1(void *, uint32_t active);
/* Inclusive. Returns count, preserving both endpoints if capacity allows. */
int32_t sweepersim_native_view_history_v1(void *, uint64_t start, uint64_t end, SweeperSimPhysicsV1 *, uint32_t capacity);
/* Return 0 if empty or 1 for the last sample at or before tick, clamped to history. */
int32_t sweepersim_native_view_cursor_v1(void *, uint64_t tick, SweeperSimPhysicsV1 *);
int32_t sweepersim_native_view_brush_time_v1(void *, uint64_t tick, double *seconds);

int32_t sweepersim_native_view_observe_v1(void *, double seconds, double x_m, double y_m, double yaw);
/* For synchronized sessions feed map in AP seconds and observe_3d in MCU seconds.
 * Use observe only if both clocks are the same. */
int32_t sweepersim_native_view_observe_map_v1(void *, double seconds_ap, double x_m, double y_m, double yaw);
int32_t sweepersim_native_view_clear_coverage_v1(void *);
int32_t sweepersim_native_view_observe_3d_v1(void *, double seconds, double x_m, double y_m, double yaw,
    double floor_plus_z, double roll, double pitch);
typedef struct {
    uint32_t abi,size;
    uint64_t revision,first,end;
} SweeperSimViewRangeV1;
typedef struct {
    uint32_t abi,size;
    uint64_t tick;
    float ax,ay,az,bx,by,bz,tx,ty,tz;
    uint32_t join;
} SweeperSimViewSweep3V1;
/* Absolute offsets in [first,end). A changed revision invalidates cached offsets.
 * Pass NULL, 0 to query the range. Copy begins at max(first, offset). */
int32_t sweepersim_native_view_sweeps_v1(void *, uint64_t tick, uint32_t side, uint64_t offset,
    SweeperSimViewSweep3V1 *out, uint32_t capacity, SweeperSimViewRangeV1 *info);
/* Count of newest sweeps that fit. Main roller ends and side-brush tips in metres.
 * The short form uses UINT64_MAX and side=0. Only model 4 also has side=1. */
int32_t sweepersim_native_view_coverage_v1(void *, SweeperSimViewSweepV1 *, uint32_t capacity);
int32_t sweepersim_native_view_coverage_at_v1(void *, uint64_t tick, uint32_t side, SweeperSimViewSweepV1 *, uint32_t capacity);

/* Supply one complete ROBOT_MAP_* line. Invalid frames leave prior data intact.
 * State 0 unknown, 1 none, 2 empty, 3 unreadable, 4 ok.
 * Flags 1 pose, 2 route gap, 4 fit. Rigid map-to-world transform in m, radians. */
/* Feed AP lines in original order before map_line. Supply POSE, CORE, MAP and
 * ROBOT_MAP_* here in place of manual observe_map calls. */
int32_t sweepersim_native_view_clock_line_v1(void *, const uint8_t *, uint32_t bytes);
int32_t sweepersim_native_view_map_line_v1(void *, const uint8_t *, uint32_t bytes);
int32_t sweepersim_native_view_map_v1(void *, SweeperSimViewMapV1 *);
/* The robot's rooms (ROBOT_MAP_ROOMS): box in the grid's frame, count rooms,
   one byte per cell (0 none, else the room number), and a label cell per room
   (column and row of the box). Set out->size. Cells and labels are copied only
   when their capacity holds them all. revision changes with every new plane. */
typedef struct { uint32_t abi,size,x,y,w,h,count,reserved; uint64_t revision; } SweeperSimViewRoomsV1;
typedef struct { uint32_t id,column,row,cells; } SweeperSimViewRoomLabelV1;
int32_t sweepersim_native_view_map_rooms_v1(void *, SweeperSimViewRoomsV1 *, uint8_t *cells, uint32_t capacity,
                                     SweeperSimViewRoomLabelV1 *labels, uint32_t label_capacity);
/* Return cell count or point count. Size from width*height or route_count. */
int32_t sweepersim_native_view_cells_v1(void *, uint8_t *, uint32_t capacity);
int32_t sweepersim_native_view_route_v1(void *, float *xy_mm, uint32_t capacity_points);

typedef struct {
    uint32_t abi,size,width,height;
    double cell,scanner;
} SweeperSimViewScanV1;
/* Dimensions query with NULL,0. Count on success. Unknown 0, wall 1, floor 2. */
int32_t sweepersim_native_view_scan_v1(const char *mesh_path, uint32_t width, uint32_t height,
    double cell, const char *grid, double scanner_m, SweeperSimViewScanV1 *info, uint8_t *cells, uint32_t capacity);

/* Sequential TLM2 bytes beginning with file header, up to 4 MiB per call.
 * Available bits 1 power, 2 first compass, 4 second compass, 8 end marker (not index verification). */
int32_t sweepersim_native_view_telemetry_v1(void *, const uint8_t *, uint32_t bytes);
int32_t sweepersim_native_view_electrical_v1(void *, SweeperSimViewElectricalV1 *);
#ifdef __cplusplus
}
#endif
#endif
