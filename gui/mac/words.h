/* SPDX-License-Identifier: Apache-2.0 */
/* The finished rows of the macOS app's library: what gui/shared words for the
   Linux and Windows apps, as JSON. The engine's own functions are in
   session.h; these answer the same way. `write` gets the answer once and the
   status is 0; 1 has had the sentence to show, -1 the words panicked.
   None of them waits, locks or reads a file but sweepersim_words_robots_v1,
   which reads every description and belongs off the thread that draws. */
#ifndef SWEEPERSIM_WORDS_V1_H
#define SWEEPERSIM_WORDS_V1_H
#include "../../crates/engine/src/abi/session.h"

#define SWEEPERSIM_WORDS_LIDAR 1u        /* the robot has a scanner */
#define SWEEPERSIM_WORDS_DATA_READY 2u   /* its board names the IMU's data-ready pin */
#define SWEEPERSIM_WORDS_RECORD_WHOLE 4u /* no transfer of the run was lost */

/* The labels of each robot's sensor drawing, left column then right, each from
   the front to the back: {robot: [{"name", "part", "left", "at": [x, y],
   "detail"}]}. extra_json as for sweepersim_catalog_v1;
   language: a locale name, for every later answer. */
int32_t sweepersim_words_robots_v1(const char *extra_json, const char *language,
    sweepersim_write out, void *user);

/* The robot column: {"parts": {part: {"state": "normal"|"alert"|"no_signal"|
   "not_modelled", "text", "detail", "rate"}}, "tiles": [{"title", "value",
   "note", "help", "unavailable"}]}. live: the run's newest row; mcu: the row
   of an MCU alone, else NULL; both NULL while nothing runs. drdy: the
   data-ready edges the transfers hold. imu_bus: the board's, or NULL. */
int32_t sweepersim_words_column_v1(const sweepersim_live_v1 *live,
    const sweepersim_mcu_v1 *mcu, uint32_t flags, uint64_t drdy,
    const char *imu_bus, sweepersim_write out, void *user);

/* The joints of one physics sample of the views (232 bytes):
   {"single": [{"label", "value", "right"}], "paired": [...]}. */
int32_t sweepersim_words_joints_v1(const void *physics, uint32_t flags,
    sweepersim_write out, void *user);

/* What a page of the details window reads. A pointer a page does not use, or
   has nothing for, is NULL. */
typedef struct {
    const char *page;   /* "chassis", "motors", "imu", "sensors",
                           "processors" or "power" */
    const sweepersim_live_v1 *live;
    const sweepersim_mcu_v1 *mcu;
    const sweepersim_truth_v1 *truth;
    const void *physics;    /* a physics sample of the views */
    const void *electrical; /* the views' electrical record */
    const char *list_json;  /* sensors: [[label, part]]; processors: {name: value} */
    uint64_t count, lost, events; /* chassis: of the physics history */
    uint32_t flags, reserved;
} sweepersim_words_page;

/* The page's text, a JSON string. */
int32_t sweepersim_words_page_v1(const sweepersim_words_page *page,
    sweepersim_write out, void *user);
#endif
