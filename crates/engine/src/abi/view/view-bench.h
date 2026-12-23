/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_VIEW_BENCH_V1_H
#define SWEEPERSIM_VIEW_BENCH_V1_H
#include "view-stream.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Independent bench display per reset. No engine state or telemetry file
   access. Input is the typed JSON binding. All lengths count rows. */
typedef struct {
    uint32_t abi,size,beamCount,hits,lastIndex,flags;
    double minimum,maximum;
    const SweeperSimStreamRayV1 *beams;
} SweeperSimBenchScanV1;
typedef struct { uint32_t abi,size; uint64_t tick; double duty,speed; } SweeperSimBenchDriveV1;
void *sweepersim_native_view_bench_create_v1(void);
void sweepersim_native_view_bench_free_v1(void *bench);
/* mode 0 timed samples, 1 replace with preview, 2 replace with existing
   live sweep for rendering, preserving the caller's separate trajectory.
   The first timed ray clears preview. Submit empty mode 0 for pose only.
   Set out->size. flags 1 clear trail, 2 append (x,y), 4 preview, 8 lastIndex
   valid. minimum and maximum are in metres and valid when hits>0. beams in
   bin order borrow from the handle until the next scan or free. */
int32_t sweepersim_native_view_bench_scan_v1(void *bench,uint32_t mode,double x,double y,
    const SweeperSimStreamRayV1 *rays,uint32_t count,SweeperSimBenchScanV1 *out);
/* format 0 chronological scan/preview CSV, 1 numeric per-bin CSV.
   Writes UTF-8 by synchronous callback. */
int32_t sweepersim_native_view_bench_csv_v1(void *bench,uint32_t format,SweeperSimTraceWriteV1 write,void *ctx);
/* Set out->size. present bits 1 motion, 2 sensors, 4 LiDAR. Returns 1
   for a new paired sample, 0 if incomplete or the same tick, <0 on error. */
int32_t sweepersim_native_view_bench_drive_v1(void *bench,uint64_t tick,uint32_t present,
    double leftDuty,double rightDuty,double leftSpeed,double rightSpeed,SweeperSimBenchDriveV1 *out);
#ifdef __cplusplus
}
#endif
#endif
