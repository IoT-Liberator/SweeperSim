/* SPDX-License-Identifier: GPL-2.0-only */
// Compiled into the worker's private ARM-only Unicorn build. Export the
// dispatch thunk here because arm_cpu_do_interrupt is internal to Unicorn.
#include "unicorn/unicorn.h"
__declspec(dllexport) int dispatch_current(uc_engine *, int);
struct generic_timer;
__declspec(dllexport) int install_generic_timer(uc_engine *, struct generic_timer *, uint32_t);
__declspec(dllexport) void invalidate_code(uc_engine *, uint64_t, uint64_t);
#include "arm_dispatch.c"

typedef struct clock_budget {
    int64_t left;
    uc_hook hook;
} clock_budget;

uc_err uc_set_block_budget(uc_engine *, int64_t *);

__declspec(dllexport) int install_budget(uc_engine *uc, clock_budget *budget) {
    return uc_set_block_budget(uc, &budget->left);
}
