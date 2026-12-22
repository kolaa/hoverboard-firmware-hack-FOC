/*
 * Hardware side of the MOE owner: the only place that writes a 0 -> 1 MOE
 * transition. Register access is confined here (and to the protective clear
 * helpers used by the fault paths).
 */
#ifndef POWER_OUTPUT_RUNTIME_H
#define POWER_OUTPUT_RUNTIME_H

#include <stdint.h>
#include "power_output.h"

void PowerOutput_Init(void);

/* Main loop: publish / revoke the permission. */
void PowerOutput_Request(void);
void PowerOutput_Revoke(void);

/* Protective paths (SysTick, fault): invalidate and clear MOE. */
void PowerOutput_Inhibit(void);

/* Early-return guard: clear MOE without touching the permission. */
void PowerOutput_KeepOff(void);

/* Terminal fault path: clear both bridges, zero commands and invalidate the
 * permission. Called from NMI/HardFault, which never return. */
void PowerOutput_FaultTerminal(void);

int PowerOutput_Armed(void);
uint32_t PowerOutput_Generation(void);
uint32_t PowerOutput_MaxMoeGapCycles(void);

/* Called at the end of the FOC interrupt with fresh inputs. */
void PowerOutput_FocStep(const power_output_inputs_t *in);

#endif /* POWER_OUTPUT_RUNTIME_H */
