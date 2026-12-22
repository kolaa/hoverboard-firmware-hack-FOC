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

/* Main loop: publish the logical ARM intent, then publish / revoke the
 * hardware permission. */
void PowerOutput_SetArmGeneration(uint32_t gen);
void PowerOutput_Request(void);
void PowerOutput_Revoke(void);

/* Protective paths (SysTick, fault): invalidate and clear MOE. */
void PowerOutput_Inhibit(void);

/* Current-limit clear: classify the cause and clear both MOE bits. */
void PowerOutput_Chop(void);

/* Early-return guard: clear MOE without touching the permission. */
void PowerOutput_KeepOff(void);

/* Terminal fault path: clear both bridges, zero commands and invalidate the
 * permission. Called from NMI/HardFault, which never return. */
void PowerOutput_FaultTerminal(void);

int PowerOutput_Armed(void);
power_off_cause_t PowerOutput_OffCause(void);
uint32_t PowerOutput_Generation(void);
uint32_t PowerOutput_MaxMoeGapCycles(void);      /* on direction, two writes */
uint32_t PowerOutput_MaxMoeOffGapCycles(void);   /* off direction, two writes */

#ifdef POWER_OUTPUT_TEST_HOOKS
/* Host test only: make the next N MOE clear readbacks fail / keep AOE set. */
void PowerOutput_TestInjectClearFail(int n);
void PowerOutput_TestInjectAoeStuck(int n);
#endif

/* Called at the end of the FOC interrupt with fresh inputs. */
void PowerOutput_FocStep(const power_output_inputs_t *in);

#endif /* POWER_OUTPUT_RUNTIME_H */
