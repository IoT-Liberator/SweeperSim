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

/* What the app's menus and file panels share with the other apps: {"guide":
   the getting-started guide's address, "recording", "scan", "transfers":
   {"extension", "name": what a new file is offered under}}. A recording's name
   holds the time of the call. */
int32_t sweepersim_words_shell_v1(sweepersim_write out, void *user);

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

/* What a board's parts are called: {"channels": {id: {"title", "listed"}},
   "peripherals": {id: name}, "sources": {number: name}}, each name null where
   the robot has no such thing; "listed" is the name in the list of peripherals.
   board_json: the catalog's board_names of the robot, or NULL. */
int32_t sweepersim_words_names_v1(const char *board_json, uint32_t lidar,
    sweepersim_write out, void *user);

#define SWEEPERSIM_WORDS_BENCH 8u      /* the MCU alone, without Linux */
#define SWEEPERSIM_WORDS_EMULATED 16u  /* an MCU emulated from a flash image */
#define SWEEPERSIM_WORDS_MOTOR 32u     /* a motor controller of its own */
#define SWEEPERSIM_WORDS_MCU_RUN 64u   /* a board or the MCU alone */
#define SWEEPERSIM_WORDS_LINUX_RUN 128u /* a board with its Linux side */
#define SWEEPERSIM_WORDS_TRACED 512u   /* transfers are counted */
#define SWEEPERSIM_WORDS_GAPS 1024u    /* some were not recorded */

/* What the MCU's screens are worded from. */
typedef struct {
    const char *part;      /* "card", "detail", "latest", "diagram", "dump"
                              (the details window's registers) or "registers"
                              (all of them) */
    const char *selection; /* detail, latest: a channel's or peripheral's id */
    const sweepersim_live_v1 *live;
    const sweepersim_mcu_v1 *mcu; /* of an MCU alone */
    const char *facts_json; /* {"board": board_names, "registers": {name: value},
                               "core", "chip", "linux_chip", "file", "line",
                               "ticks_per_turn", "sample_hz", "bumper_trigger"},
                               each left out where not known */
    const uint64_t *counts;       /* 13: transfers by channel number */
    const uint64_t (*events)[4];  /* latest: tick, channel, a, b */
    uint64_t events_len;
    double lamp_pct;              /* below 0: no lamp is driven */
    uint32_t flags, reserved;
    /* diagram: its size, and the advance width of `text` in the font the app
       writes it in. role: 0 a box's title, 1 its second text, 2 a wire's kind,
       3 its value, 4 the chip's name, 5 what runs on it, 6 a value on it, 7 its
       last line. None: nothing is fitted. */
    double width, height;
    double (*measure)(void *user, const char *text, double size, uint32_t role);
    void *measure_user;
} sweepersim_words_mcu;

/* "card": {"title", "rows": [[id, name, value]], "registers": [[name, value]]
   or null, "counts": {channel: text}}; "detail": [[name, value]]; "latest":
   [line], newest first; "diagram": {"line", "values": [[name, value]],
   "nodes": [{"id", "left", "peripheral", "title", "subtitle", "link", "value",
   "spoken"}]}; with "measure" also "fit": {"side", "chip", "name", "line",
   "values": [text], "phase"} and in each node "fit": {"height", "title",
   "subtitle", "link", "value"}, each text {"lines", "size"} or null; "dump", "registers": a string. A value not told is null. */
int32_t sweepersim_words_mcu_v1(const sweepersim_words_mcu *input,
    sweepersim_write out, void *user);

/* The sync chip, the status bar and the counters. run_json: {"bench",
   "board", "motor", "running", "lagging": bool, "asked", "reached", "gap_ms",
   "seconds", "tick", "led": number, "clock": text, "counters": {name: count}},
   what is not known left out. {"chip": {"marks": [{"name", "mark": "ok",
   "lagging", "idle" or null}], "note", "speed", "offset", "spoken"}, "time",
   "tick", "mode", "modelled", "counted": {name: text}}. */
int32_t sweepersim_words_run_v1(const char *run_json, sweepersim_write out,
    void *user);

/* The robot's map in words. map_json: {"bench", "told", "running": bool,
   "status": the engine's, left out before it was read, "why", "width",
   "height", "cell" (m), "walls", "rooms", "path", "time" (s), "pairs",
   "fit": [rms m, peak m, turn rad], "pose": [x m, y m]}. {"state", "line",
   "summary", "alignment", "orientation", "description"}; state is null where
   there is a map to show, orientation where it cannot lie in the scene. */
int32_t sweepersim_words_map_v1(const char *map_json, sweepersim_write out,
    void *user);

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
