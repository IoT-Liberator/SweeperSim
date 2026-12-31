/* SPDX-License-Identifier: Apache-2.0 */
/* The two answers of the macOS app's library that need no run, as JSON; what
   the window says of a run is asked for through app.h. The engine's own
   functions are in session.h; these answer the same way. `write` gets the answer once and the
   status is 0; 1 has had the sentence to show, -1 the words panicked.
   None of them waits, locks or reads a file but sweepersim_words_robots_v1,
   which reads every description and belongs off the thread that draws. */
#ifndef SWEEPERSIM_WORDS_V1_H
#define SWEEPERSIM_WORDS_V1_H
#include "../../crates/engine/src/abi/session.h"

/* What the app's menus and file panels share with the other apps: {"guide":
   the getting-started guide's address, "recording", "scan", "transfers":
   {"extension", "name": what a new file is offered under}, "bench_steps":
   [{"ticks", "title"}]}. A recording's name holds the time of the call. */
int32_t sweepersim_words_shell_v1(sweepersim_write out, void *user);

/* The labels of each robot's sensor drawing, left column then right, each from
   the front to the back: {robot: [{"name", "part", "left", "at": [x, y],
   "detail"}]}. extra_json as for sweepersim_catalog_v1;
   language: a locale name, for every later answer. */
int32_t sweepersim_words_robots_v1(const char *extra_json, const char *language,
    sweepersim_write out, void *user);
#endif
