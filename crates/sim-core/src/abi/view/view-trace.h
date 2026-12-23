/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_VIEW_TRACE_V1_H
#define SWEEPERSIM_VIEW_TRACE_V1_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* Single owner per trace. Tuples remain lossless, including DLDO millivolts.
   channels 1..7 bench, 8 keys, 9 bumper (left bit 0, right bit 1),
   10/11 UART0 tx/rx, 12 scanner burst, 13 TWI1 ACK, 14 DLDO. */
typedef struct { uint64_t tick,channel,a,b; } SweeperSimTraceEventV1;
typedef struct {
    uint32_t abi,size;
    uint64_t first,end; /* retained absolute IDs [first,end) */
    const uint8_t *console; /* new complete lines + current partial, borrowed until next push */
    uint64_t bytes;
} SweeperSimTraceSpanV1;
typedef struct {
    uint64_t tick,ms;
    int32_t left,right;
    double values[11]; /* NaN for missing */
} SweeperSimTraceMotionV1;
/* Returns required count. NULL + 0 queries, short buffer untouched. Negative on
   malformed input / different kind. kind 0 either, 1 MCU_EVENTS, 2 LINUX_EVENTS. */
int32_t sweepersim_native_view_events_v1(const uint8_t *line,uint32_t bytes,uint32_t kind,SweeperSimTraceEventV1 *out,uint32_t capacity);
void *sweepersim_native_view_trace_create_v1(void);
void sweepersim_native_view_trace_free_v1(void *trace);
/* Compacts rows in place, returns accepted count. Bit (1u<<channel) selects a
   channel. On overflow after batch retain newest keep. limit=0 is unlimited.
   Initialize span.size. Cache new rows with IDs [end-count,end), evict IDs < first. */
int32_t sweepersim_native_view_trace_push_v1(void *trace,SweeperSimTraceEventV1 *rows,uint32_t count,uint32_t mask,uint64_t limit,uint64_t keep,SweeperSimTraceSpanV1 *span);
/* Cumulative accepted counts. Scanner counts bytes. Index 0 unused. */
int32_t sweepersim_native_view_trace_counts_v1(void *trace,uint64_t totals[15]);
int32_t sweepersim_native_view_trace_pose_v1(void *trace,double x_m,double y_m); /* 1 append, 0 skip */
typedef void (*SweeperSimTraceWriteV1)(void *ctx,const uint8_t *utf8,uint32_t bytes);
/* CSV 0 bench hex, 1 numeric, 2 motion. Synchronous callback. */
int32_t sweepersim_native_view_trace_csv_v1(uint32_t format,const void *rows,uint32_t count,SweeperSimTraceWriteV1 write,void *ctx);

/* Exclusive archive recordings/<stem>.stdout, optional sibling .tlm. The
   directory is created on first use. The TLM fd/HANDLE is borrowed for record_v1/record_handle_v1.
   Close consumes the archive. discard=1 only on failed setup, before run. */
void *sweepersim_native_view_archive_open_v1(const char *recordings,const char *stem,uint32_t telemetry);
intptr_t sweepersim_native_view_archive_handle_v1(void *archive);
int32_t sweepersim_native_view_archive_write_v1(void *archive,const uint8_t *data,uint32_t bytes);
int32_t sweepersim_native_view_archive_close_v1(void *archive,uint32_t discard);

#ifdef __cplusplus
}
#endif
#endif
