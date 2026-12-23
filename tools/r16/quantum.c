/* SPDX-License-Identifier: GPL-2.0-only */
// Yield to the board between translated blocks, without a Python callback
// for every ARM instruction. The byte budget is an approximate timebase.
#include <dlfcn.h>
#include <stdint.h>
#include <unicorn/unicorn.h>
#include <unicorn/arm.h>
typedef struct clock_budget {
    int64_t left;
    uc_hook hook;
} clock_budget;
static void block(uc_engine *uc, uint64_t address, uint32_t size, void *ctx) {
    clock_budget *q = ctx;
    if (q->left <= 0) {
        uc_emu_stop(uc);
        return;
    }
    q->left -= size ? size : 4;
}
int install_budget(uc_engine *uc, clock_budget *q) {
    // The patched Unicorn keeps the same count in generated code, with no
    // call per block. A stock library has no such entry point and gets the
    // block hook; both stop at the same block.
    uc_err (*in_code)(uc_engine *, int64_t *) = dlsym(RTLD_DEFAULT, "uc_set_block_budget");
    if (in_code) {
        return in_code(uc, &q->left);
    }
    return uc_hook_add(uc, &q->hook, UC_HOOK_BLOCK, block, q, 1, 0);
}
