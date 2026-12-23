/* SPDX-License-Identifier: GPL-2.0-only */
// Private ABI of the pinned Unicorn 2.1.4 ARM backend, not a Linux patch.
#include "qemu/typedefs.h"
#include "unicorn/unicorn.h"
#include "sysemu/cpus.h"
#include "sysemu/tcg.h"
#include "cpu.h"
#include "uc_priv.h"
#include "exec/memory.h"
#include "exec/ram_addr.h"

int dispatch_current(uc_engine *uc, int exception) {
    CPUState *cs = uc->cpu;
    /* YIELD and WFE leave the translator as their own exception, which
     * Unicorn offers to the invalid instruction hook. The PC is already past
     * the hint, and with one core there is nothing to wait for. */
    if (exception == EXCP_UDEF && cs->exception_index == EXCP_YIELD) return 1;
    if (cs->exception_index != exception) return 0;
    arm_cpu_do_interrupt(cs);
    return 1;
}

/*
 * A device that writes guest RAM from the host, such as the eMMC DMA, goes
 * past the softmmu that retires translated code. Retire the translations of
 * the physical range it wrote.
 */
void invalidate_code(uc_engine *uc, uint64_t address, uint64_t size) {
    MemoryRegion *mr = uc->memory_mapping(uc, address);
    if (mr && size) {
        ram_addr_t start = memory_region_get_ram_addr(mr) + (address - mr->addr);
        tb_invalidate_phys_range(uc, start, start + size);
    }
}

/*
 * The ARM generic timer for guests other than the vendor kernel.
 *
 * Unicorn has the coprocessor registers but no clock behind them. Here their
 * read and write functions are replaced, so every encoding works with any
 * core register, in any code: a kernel image, a compressed one, modules,
 * generated code and user space where CNTKCTL allows it. The counter is the
 * board's virtual time. Both the secure and the non-secure banks are covered.
 *
 * The state layout is `TimerState` in crates/unicorn-worker/src/engine.rs.
 */
struct generic_timer {
    uint64_t value;
    uint32_t control;
    uint64_t deadline;
    uint64_t calls;
    uint32_t virt_control;
    uint64_t virt_deadline;
};

/* Ticks one counter read takes, so that a polling delay loop ends. */
#define COUNTER_READ_TICKS 48

enum { PHYSICAL, VIRTUAL };

static struct generic_timer *timer_of(const ARMCPRegInfo *ri) {
    return (struct generic_timer *)ri->opaque;
}

static uint64_t count_read(CPUARMState *env, const ARMCPRegInfo *ri) {
    struct generic_timer *t = timer_of(ri);
    t->calls++;
    t->value += COUNTER_READ_TICKS;
    /* CNTVOFF is zero without a hypervisor: both counters read the same. */
    return t->value;
}

static uint32_t *control_of(struct generic_timer *t, int which) {
    return which == VIRTUAL ? &t->virt_control : &t->control;
}

static uint64_t *deadline_of(struct generic_timer *t, int which) {
    return which == VIRTUAL ? &t->virt_deadline : &t->deadline;
}

#define TIMER_REGISTERS(prefix, which)                                              \
    static uint64_t prefix##_ctl_read(CPUARMState *env, const ARMCPRegInfo *ri) {   \
        struct generic_timer *t = timer_of(ri);                                     \
        uint32_t control = *control_of(t, which);                                   \
        t->calls++;                                                                 \
        if ((control & 1) && t->value >= *deadline_of(t, which)) control |= 4;      \
        return control;                                                             \
    }                                                                               \
    static void prefix##_ctl_write(CPUARMState *env, const ARMCPRegInfo *ri,        \
                                   uint64_t value) {                                \
        *control_of(timer_of(ri), which) = value & 3;                               \
    }                                                                               \
    static uint64_t prefix##_cval_read(CPUARMState *env, const ARMCPRegInfo *ri) {  \
        return *deadline_of(timer_of(ri), which);                                   \
    }                                                                               \
    static void prefix##_cval_write(CPUARMState *env, const ARMCPRegInfo *ri,       \
                                    uint64_t value) {                               \
        *deadline_of(timer_of(ri), which) = value;                                  \
    }                                                                               \
    static uint64_t prefix##_tval_read(CPUARMState *env, const ARMCPRegInfo *ri) {  \
        struct generic_timer *t = timer_of(ri);                                     \
        t->value += COUNTER_READ_TICKS;                                             \
        return (uint32_t)(*deadline_of(t, which) - t->value);                       \
    }                                                                               \
    static void prefix##_tval_write(CPUARMState *env, const ARMCPRegInfo *ri,       \
                                    uint64_t value) {                               \
        struct generic_timer *t = timer_of(ri);                                     \
        *deadline_of(t, which) = t->value + (int64_t)(int32_t)value;                \
    }

TIMER_REGISTERS(physical, PHYSICAL)
TIMER_REGISTERS(virtual, VIRTUAL)

struct timer_register {
    uint8_t is64, crn, crm, opc1, opc2;
    CPReadFn *read;
    CPWriteFn *write;
};

/* Replace one register's functions in both security banks. */
static int hook_register(ARMCPU *cpu, struct generic_timer *t,
                         const struct timer_register *r) {
    int found = 0;
    for (int ns = 0; ns < 2; ns++) {
        uint32_t key = ENCODE_CP_REG(15, r->is64, ns, r->crn, r->crm, r->opc1, r->opc2);
        ARMCPRegInfo *ri = (ARMCPRegInfo *)get_arm_cp_reginfo(cpu->cp_regs, key);
        if (!ri) continue;
        ri->readfn = r->read;
        ri->writefn = r->write ? r->write : arm_cp_write_ignore;
        ri->opaque = t;
        found = 1;
    }
    return found;
}

/* Returns 0, or 1 + the index of a register this Unicorn does not have. */
int install_generic_timer(uc_engine *uc, struct generic_timer *t, uint32_t hz) {
    static const struct timer_register registers[] = {
        {1, 0, 14, 0, 0, count_read, NULL},                        /* CNTPCT */
        {1, 0, 14, 1, 0, count_read, NULL},                        /* CNTVCT */
        {1, 0, 14, 2, 0, physical_cval_read, physical_cval_write}, /* CNTP_CVAL */
        {1, 0, 14, 3, 0, virtual_cval_read, virtual_cval_write},   /* CNTV_CVAL */
        {0, 14, 2, 0, 0, physical_tval_read, physical_tval_write}, /* CNTP_TVAL */
        {0, 14, 2, 0, 1, physical_ctl_read, physical_ctl_write},   /* CNTP_CTL */
        {0, 14, 3, 0, 0, virtual_tval_read, virtual_tval_write},   /* CNTV_TVAL */
        {0, 14, 3, 0, 1, virtual_ctl_read, virtual_ctl_write},     /* CNTV_CTL */
    };
    /* Unicorn creates the CPU lazily; any register access does it. */
    uint32_t unused;
    uc_reg_read(uc, UC_ARM_REG_R0, &unused);
    ARMCPU *cpu = ARM_CPU(uc->cpu);
    for (unsigned i = 0; i < sizeof(registers) / sizeof(registers[0]); i++) {
        if (!hook_register(cpu, t, &registers[i])) return 1 + i;
    }
    cpu->env.cp15.c14_cntfrq = hz;
    return 0;
}
