/* SPDX-License-Identifier: GPL-2.0-only */
// The AArch64 side of `crates/unicorn-a64`, against the private ABI of the
// pinned Unicorn 2.1.4: registers, the IRQ input, exception entry, a generic
// timer whose counter is the number of instructions executed, and the two
// rules that let that counter pass a guest's waiting.
#include "qemu/typedefs.h"
#include "unicorn/unicorn.h"
#include "sysemu/cpus.h"
#include "cpu.h"
#include "kvm-consts.h"
#include "internals.h"
#include "uc_priv.h"
#include <stdlib.h>

#ifdef _MSC_VER
#include <intrin.h>
#define A64_API __declspec(dllexport)
#define A64_THREAD __declspec(thread)
#else
#define A64_API
#define A64_THREAD __thread
#endif

/* Layout of `Clock` in crates/unicorn-a64/src/engine.rs. `left` is the block
 * budget of the patched Unicorn, in code bytes: 4 an instruction. */
struct a64_clock {
    int64_t left, given;
    uint64_t done, offset, hz, rate, limit;
    uint64_t cval[2];
    uint32_t ctl[2];
    uint32_t masked;
    /* Ticks the clock moves on each pass of the spin rule and after each
     * round of the polling rule. 0: the rule is off. */
    uint64_t spin_step, poll_step;
};
enum { VIRT, PHYS };

extern void (*uc_a64_level_hook)(CPUARMState *env, int number);
uc_err uc_set_block_budget(uc_engine *, int64_t *);

#define PERIODS 8
#define ROUNDS 3
#define WORK_BETWEEN 4096 /* instructions of a thread between two calls */
#define THREADS 64

/* What the polling rule knows of one thread of the guest. A thread that waits
 * in user space or in the kernel keeps it while others run. */
struct thread {
    uint64_t tpidr, ttbr, pc, call, returned_at;
    uint64_t seen[PERIODS], count, repeated[PERIODS + 1], since;
    int in_call;
};

struct a64 {
    uc_engine *uc;
    struct a64_clock *clock;
    /* The spin rule's last read of the counter. */
    uint64_t spin_pc, spin_at, spins;
    struct thread threads[THREADS];
};

/* The engine that runs on this thread, for the hook that gets no more than a
 * CPU's state. */
static A64_THREAD struct a64 *running;

/* a * b / c, rounded down, or up if `up`. */
static uint64_t muldiv(uint64_t a, uint64_t b, uint64_t c, int up) {
#ifdef _MSC_VER
    uint64_t high, rest, low = _umul128(a, b, &high);
    uint64_t quotient = _udiv128(high, low, c, &rest);
    return quotient + (up && rest);
#else
    unsigned __int128 product = (unsigned __int128)a * b;
    return (uint64_t)((product + (up ? c - 1 : 0)) / c);
#endif
}

/* Code bytes executed so far. */
static uint64_t executed(const struct a64_clock *c) {
    return c->done + (uint64_t)(c->given - c->left);
}

static uint64_t count(const struct a64_clock *c) {
    return c->offset + muldiv(executed(c) / 4, c->hz, c->rate, 0);
}

/* Stop the run no later than the block in which the counter reaches `at`. */
A64_API void a64_cut(struct a64_clock *c, uint64_t at) {
    int64_t need = 0;
    if (at > count(c)) {
        uint64_t instructions = muldiv(at - c->offset, c->rate, c->hz, 1);
        need = (int64_t)(instructions * 4 - executed(c));
    }
    if (need < c->left) {
        c->given -= c->left - need;
        c->left = need;
    }
}

/* Let the clock pass `ticks` without executing. It is taken from the block
 * budget, so it never passes the point the run was to stop at: the next timer
 * or device event. */
static void pass(struct a64_clock *c, uint64_t ticks) {
    int64_t take = (int64_t)muldiv(ticks, c->rate, c->hz, 0) * 4;
    if (take > c->left) take = c->left;
    if (take > 0) c->left -= take;
}

/*
 * The polling rule. A polling thread makes the same short cycle of system
 * calls (PC, number, arguments, result), over and over, with little work
 * between them. Its rounds cost the host as much as work does, and waiting is
 * all they do. After each round the clock moves on by a bounded step, which to
 * the guest is no more than a slower CPU during that thread's turn. Interrupts
 * and faults that come back to the same thread do not break a cycle: a Linux
 * guest takes thousands of them a second, and no cycle would ever be seen.
 */
static uint64_t mix(uint64_t h, uint64_t v) { return (h ^ v) * 0x100000001b3ull; }

static void forget(struct thread *t) {
    t->count = t->since = 0;
    for (int p = 0; p <= PERIODS; p++) t->repeated[p] = 0;
}

static struct thread *thread_of(struct a64 *a, CPUARMState *env) {
    uint64_t tpidr = env->cp15.tpidr_el[0], ttbr = env->cp15.ttbr0_el[1];
    struct thread *t = &a->threads[mix(mix(0xcbf29ce484222325ull, tpidr), ttbr) >> 58];
    if (t->tpidr != tpidr || t->ttbr != ttbr) {
        forget(t);
        t->in_call = 0;
        t->tpidr = tpidr;
        t->ttbr = ttbr;
    }
    return t;
}

/* Told of each exception the guest enters, and of each return to EL0 (-1). */
static void level(CPUARMState *env, int number) {
    struct a64 *a = running;
    if (!a || !a->clock->poll_step) return;
    if (number >= 0 && (number != EXCP_SWI || arm_current_el(env) != 0)) return;
    struct a64_clock *c = a->clock;
    uint64_t now = executed(c);
    struct thread *t = thread_of(a, env);
    if (number >= 0) {
        /* Instructions are charged a block at a time, so this is coarse. */
        if (t->in_call || now - t->returned_at > 4 * WORK_BETWEEN) forget(t);
        t->pc = env->pc;
        t->call = mix(mix(0xcbf29ce484222325ull, env->pc), env->xregs[8]);
        for (int n = 0; n < 6; n++) t->call = mix(t->call, env->xregs[n]);
        t->in_call = 1;
        return;
    }
    if (!t->in_call || env->pc != t->pc) {
        /* Back from an interrupt or a fault; or, if a call was out, into a
         * signal's handler. */
        if (t->in_call) forget(t);
        t->returned_at = now;
        return;
    }
    t->in_call = 0;
    t->returned_at = now;
    uint64_t call = mix(t->call, env->xregs[0]);
    int period = 0;
    for (int p = 1; p <= PERIODS; p++) {
        int again = t->count >= (uint64_t)p && t->seen[(t->count - p) % PERIODS] == call;
        t->repeated[p] = again ? t->repeated[p] + 1 : 0;
        if (!period && t->repeated[p] >= (uint64_t)ROUNDS * p) period = p;
    }
    t->seen[t->count++ % PERIODS] = call;
    /* A whole round runs after each step, so it sees what has changed. */
    if (!period || ++t->since < (uint64_t)period) return;
    t->since = 0;
    if (a->uc->cpu->interrupt_request & CPU_INTERRUPT_HARD) return;
    pass(c, c->poll_step);
    t->returned_at = executed(c);
}

static uint64_t frq_read(CPUARMState *env, const ARMCPRegInfo *ri) {
    return ((struct a64 *)ri->opaque)->clock->hz;
}

/* The spin rule: the same instruction reading the counter again within a few
 * instructions, three times over and with no device access in between, is
 * waiting for the counter. */
static uint64_t cnt_read(CPUARMState *env, const ARMCPRegInfo *ri) {
    struct a64 *a = ri->opaque;
    struct a64_clock *c = a->clock;
    if (c->spin_step) {
        if (env->pc == a->spin_pc && executed(c) - a->spin_at <= 4 * 64) {
            if (++a->spins >= 3) pass(c, c->spin_step);
        } else {
            a->spins = 0;
        }
        a->spin_pc = env->pc;
        a->spin_at = executed(c);
    }
    return count(c);
}

/* A device access: what the guest reads next may not be the counter's doing. */
A64_API void a64_accessed(struct a64 *a) { a->spin_pc = 0; }

static void rearm(struct a64_clock *c, int which) {
    if (which == VIRT && !c->masked && (c->ctl[VIRT] & 3) == 1 && c->cval[VIRT] < c->limit) {
        a64_cut(c, c->cval[VIRT]);
    }
}

static int which_of(const ARMCPRegInfo *ri) { return ri->crm == 3 ? VIRT : PHYS; }

static struct a64_clock *clock_of(const ARMCPRegInfo *ri) { return ((struct a64 *)ri->opaque)->clock; }

static uint64_t ctl_read(CPUARMState *env, const ARMCPRegInfo *ri) {
    struct a64_clock *c = clock_of(ri);
    int w = which_of(ri);
    uint32_t v = c->ctl[w] & 3;
    if ((v & 1) && count(c) >= c->cval[w]) v |= 4;
    return v;
}
static void ctl_write(CPUARMState *env, const ARMCPRegInfo *ri, uint64_t v) {
    clock_of(ri)->ctl[which_of(ri)] = v & 3;
    rearm(clock_of(ri), which_of(ri));
}
static uint64_t cval_read(CPUARMState *env, const ARMCPRegInfo *ri) { return clock_of(ri)->cval[which_of(ri)]; }
static void cval_write(CPUARMState *env, const ARMCPRegInfo *ri, uint64_t v) {
    clock_of(ri)->cval[which_of(ri)] = v;
    rearm(clock_of(ri), which_of(ri));
}
static uint64_t tval_read(CPUARMState *env, const ARMCPRegInfo *ri) {
    return (uint32_t)(clock_of(ri)->cval[which_of(ri)] - count(clock_of(ri)));
}
static void tval_write(CPUARMState *env, const ARMCPRegInfo *ri, uint64_t v) {
    cval_write(env, ri, count(clock_of(ri)) + (int64_t)(int32_t)v);
}

static int replace(struct a64 *a, int crm, int op2, CPReadFn *read, CPWriteFn *write) {
    ARMCPU *cpu = ARM_CPU(a->uc->cpu);
    ARMCPRegInfo *ri = (ARMCPRegInfo *)get_arm_cp_reginfo(
        cpu->cp_regs, ENCODE_AA64_CP_REG(CP_REG_ARM64_SYSREG_CP, 14, crm, 3, 3, op2));
    if (!ri) return 0;
    ri->opaque = a;
    ri->readfn = read;
    if (write) ri->writefn = write;
    ri->type = (ri->type & ~(ARM_CP_CONST | ARM_CP_ALIAS)) | ARM_CP_IO | ARM_CP_NO_RAW;
    return 1;
}

static CPUARMState *env_of(uc_engine *uc) { return &ARM_CPU(uc->cpu)->env; }

/* Take over the timer of `uc`'s CPU and leave it as a boot loader does: EL1,
 * non-secure and AArch64. Null if a register is missing. */
A64_API struct a64 *a64_open(uc_engine *uc, struct a64_clock *clock) {
    struct a64 *a = calloc(1, sizeof *a);
    if (!a) return NULL;
    a->uc = uc;
    a->clock = clock;
    int ok = replace(a, 0, 0, frq_read, NULL);
    ok &= replace(a, 0, 1, cnt_read, NULL);
    ok &= replace(a, 0, 2, cnt_read, NULL);
    for (int crm = 2; crm <= 3; crm++) {
        ok &= replace(a, crm, 0, tval_read, tval_write);
        ok &= replace(a, crm, 1, ctl_read, ctl_write);
        ok &= replace(a, crm, 2, cval_read, cval_write);
    }
    if (!ok) {
        free(a);
        return NULL;
    }
    CPUARMState *env = env_of(uc);
    env->cp15.scr_el3 |= SCR_NS | SCR_RW | SCR_HCE;
    env->cp15.hcr_el2 |= HCR_RW;
    env->aarch64 = 1;
    pstate_write(env, 0x3c5);
    arm_rebuild_hflags(env);
    uc_a64_level_hook = level;
    return a;
}

A64_API void a64_close(struct a64 *a) { free(a); }

/* Have generated code count the block budget in `left`. Not an exported
 * function of Unicorn's on Windows, hence here. */
A64_API int a64_budget(uc_engine *uc, int64_t *left) { return uc_set_block_budget(uc, left); }

/* Run from where the CPU stands until the block budget is spent or something
 * stops it. */
A64_API uc_err a64_run(struct a64 *a) {
    running = a;
    uc_err error = uc_emu_start(a->uc, env_of(a->uc)->pc, UINT64_MAX, 0, 0);
    running = NULL;
    return error;
}

/* 0 to 30: X registers; 32: PC; 33: PSTATE. */
A64_API uint64_t a64_reg(uc_engine *uc, int n) {
    CPUARMState *env = env_of(uc);
    return n == 32 ? env->pc : n == 33 ? pstate_read(env) : env->xregs[n];
}

A64_API void a64_set_reg(uc_engine *uc, int n, uint64_t v) {
    CPUARMState *env = env_of(uc);
    if (n == 32) {
        env->pc = v;
    } else if (n == 33) {
        pstate_write(env, v);
        arm_rebuild_hflags(env);
    } else {
        env->xregs[n] = v;
    }
}

A64_API void a64_irq(uc_engine *uc, int level) {
    if (level) {
        uc->cpu->interrupt_request |= CPU_INTERRUPT_HARD;
    } else {
        uc->cpu->interrupt_request &= ~CPU_INTERRUPT_HARD;
    }
}

/* Unicorn hands the guest's own exceptions to a hook: deliver them. */
A64_API void a64_exception(uc_engine *uc, int number) {
    uc->cpu->exception_index = number;
    arm_cpu_do_interrupt(uc->cpu);
}

A64_API int a64_halted(uc_engine *uc) { return uc->cpu->halted; }
