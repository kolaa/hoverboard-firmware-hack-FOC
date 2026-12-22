/*
 * Logical ARM intent counter.
 *
 * The MOE owner binds every request to one intent generation. An intent is
 * created by an explicit ARM/DISARM/emergency event OR by the rising edge of
 * the final motor enable (which is the only intent source for variants
 * without a serial ARM command). It never returns to zero.
 */
#ifndef ARM_INTENT_H
#define ARM_INTENT_H

#include <stdint.h>

typedef struct {
  uint32_t generation;
  uint8_t  enablePrev;
} ArmIntent;

void ArmIntent_Init(ArmIntent *a);
uint32_t ArmIntent_Current(const ArmIntent *a);

/* Explicit event (ARM accepted, DISARM, emergency). Always advances. */
uint32_t ArmIntent_New(ArmIntent *a);

/* Rising edge of the final enable. Idempotent while it stays high. */
uint32_t ArmIntent_OnEnable(ArmIntent *a, uint8_t enable);

/* 1 after the 32-bit intent space is exhausted: no new intent can be
 * distinguished, so the owner permanently refuses new permissions. */
int ArmIntent_Exhausted(const ArmIntent *a);

#endif /* ARM_INTENT_H */
