/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_VIEW_BENCH_V1_H
#define SWEEPERSIM_VIEW_BENCH_V1_H
#include "view-trace.h"
#ifdef __cplusplus
extern "C" {
#endif
/* Independent bench display per reset. No engine state or telemetry file
   access. Input is the typed JSON binding. All lengths count rows. */
/* points: from x and y, to x and y, metres read. turns and path are those of
   sweepersim_ray_v1 in session.h; z are the heights of from, of to and then of
   each place of path. The CSV leaves turns, path and z out. */
typedef struct { uint64_t tick; uint32_t bin,turns; double points[5]; double path[4][2]; double z[6]; } SweeperSimRayV1;
typedef struct {
    uint32_t abi,size,beamCount,hits,lastIndex,flags;
    double minimum,maximum;
    const SweeperSimRayV1 *beams;
} SweeperSimBenchScanV1;
void *sweepersim_native_view_bench_create_v1(void);
void sweepersim_native_view_bench_free_v1(void *bench);
/* mode 0 timed samples, 1 replace with preview, 2 replace with existing
   live sweep for rendering, preserving the caller's separate trajectory.
   The first timed ray clears preview. Submit empty mode 0 for pose only.
   Set out->size. flags 1 clear trail, 2 append (x,y), 4 preview, 8 lastIndex
   valid. minimum and maximum are in metres and valid when hits>0. beams in
   bin order borrow from the handle until the next scan or free. */
int32_t sweepersim_native_view_bench_scan_v1(void *bench,uint32_t mode,double x,double y,
    const SweeperSimRayV1 *rays,uint32_t count,SweeperSimBenchScanV1 *out);
/* format 0 chronological scan/preview CSV, 1 numeric per-bin CSV.
   Writes UTF-8 by synchronous callback. */
int32_t sweepersim_native_view_bench_csv_v1(void *bench,uint32_t format,SweeperSimTraceWriteV1 write,void *ctx);
#ifdef __cplusplus
}
#endif
#endif
