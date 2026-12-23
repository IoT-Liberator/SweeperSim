/* SPDX-License-Identifier: Apache-2.0 */
#ifndef SWEEPERSIM_NODE_V1_H
#define SWEEPERSIM_NODE_V1_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

/* A trusted CPU replacement using the processor's own MMIO window.
   The plugin exports all four functions. The host owns clock and peripherals.
   Never retain the bus, call it concurrently, or unwind across this ABI.
   Addresses are absolute in the CPU's local map. Width is 1, 2 or 4 bytes.
   Callback result zero means success. Any access error ends the session. */
enum { SWEEPERSIM_NODE_ABI=1, SWEEPERSIM_NODE_READY=1 };
enum { SWEEPERSIM_PROFILE_S50=1, SWEEPERSIM_PROFILE_K10_PLUS=3 };
enum { SWEEPERSIM_ROLE_MCU=1, SWEEPERSIM_ROLE_AP=2,
       SWEEPERSIM_ROLE_DIRECT_AP=3, SWEEPERSIM_ROLE_AUXILIARY=4 };
typedef struct {
    uint32_t abi,size,profile,role,hz,budget;
    uint64_t ticks;
    void *context;
    int32_t (*read)(void *context,uint32_t addr,uint32_t width,uint32_t *value);
    int32_t (*write)(void *context,uint32_t addr,uint32_t width,uint32_t value);
} SweeperSimNodeBusV1;

/* supports must return 1 for an implemented pair and 0 otherwise.
   create returns one private context or NULL. Each live context is stepped
   and destroyed on its owner thread. A board reset creates a new context.
   step advances [ticks,ticks+budget) on the local hz clock. It returns
   0 during initialization, 1 when ready, or a negative error. */
uint32_t sweepersim_node_v1_supports(uint32_t profile,uint32_t role);
void *sweepersim_node_v1_create(uint32_t profile,uint32_t role);
int32_t sweepersim_node_v1_step(void *ctx,const SweeperSimNodeBusV1 *bus);
void sweepersim_node_v1_destroy(void *ctx);

#ifdef __cplusplus
}
#endif
#endif
