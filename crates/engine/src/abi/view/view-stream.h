/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_VIEW_STREAM_V1_H
#define SWEEPERSIM_VIEW_STREAM_V1_H
#include "view-trace.h"
#ifdef __cplusplus
extern "C" {
#endif

/* A stream belongs to one run. All output pointers (including text) borrow
   from the stream until the next call or free. Input is a complete UTF-8 line
   without CR/LF. Raw archiving remains independent of presentation. */
typedef struct { const uint8_t *ptr; uint32_t len,reserved; } SweeperSimStreamTextV1;
typedef struct { SweeperSimStreamTextV1 key,value; } SweeperSimStreamFieldV1;
typedef struct {
    uint64_t tick;
    uint32_t bin,reserved;
    double ox,oy,x,y,distance;
} SweeperSimStreamRayV1;
typedef struct { double x,y; } SweeperSimStreamPointV1;
typedef struct {
    uint32_t abi,size,kind,flags;
    uint32_t fieldCount,eventCount,beamCount,pointCount;
    uint32_t brush,paused;
    uint64_t rays,step;
    double x,y,yaw,seconds,rpm,ledPct,speed,syncGapMs;
    SweeperSimStreamTextV1 text;
    const SweeperSimStreamFieldV1 *fields;
    const SweeperSimTraceEventV1 *events;
    const SweeperSimStreamRayV1 *beams;
    const SweeperSimStreamPointV1 *points;
} SweeperSimStreamLineV1;
/* kind 0 other, 1 UART0, 2 STM32, 3 CORE, 4 POSE, 5 MAP, 6 ROBOT_MAP_*,
   7 MCU_EVENTS, 8 LINUX_EVENTS, 9 SCAN_RAYS, 10 LDS_DATA, 11 LDS_SPEED,
   12 LED_PWM, 13 CONTROL_KEY or EXPLORE_BUTTON, 14 CONTROL_PAUSE,
   15 CONTROL_STEP, 16 engine error. text is the body excluding kind.
   flags 1 display original line, 2 forward original to clock_line, 4 forward
   to map_line with AP timestamp seconds, 8 beams changed, 16 trail changed,
   32 rotating (rpm), 64 stopped, 128 PWM valid, 256 speed valid,
   512 syncGapMs valid, 1024 sync warning. ROBOT_MAP_* sets flags 2 and 4.
   Map metadata flags 2048 grid, 4096 pose, 8192 status (fields may include
   reason), 16384 step contains the optional path count for a map pose.
   brush 0 none, 1 A, 2 B, 3 C, 4 scheduled Start (acknowledged only).
   Call clock_line before map_line if both flags are set. No automatic feed
   to clock_line, map_line, trace_push or any other view. Pass events onward
   once. beams and points are the entire current sorted sweep and trail.
   bins=0 accepts the engine's full range. A nonzero bins selects [0,bins).
   Line returns 0 on success and a negative status on invalid arguments.
   Set out->size before calling. */
void *sweepersim_native_view_stream_create_v1(uint32_t bins);
int32_t sweepersim_native_view_stream_line_v1(void *stream,const uint8_t *line,uint32_t bytes,SweeperSimStreamLineV1 *out);
void sweepersim_native_view_stream_free_v1(void *stream);
#ifdef __cplusplus
}
#endif
#endif
