#include "arm_intent.h"

static uint32_t next_generation(uint32_t g) {
  if (g == 0xFFFFFFFFu) return 1;   /* skip 0, it means "no intent" */
  return g + 1;
}

void ArmIntent_Init(ArmIntent *a) {
  a->generation = 0;
  a->enablePrev = 0;
}

uint32_t ArmIntent_Current(const ArmIntent *a) { return a->generation; }

uint32_t ArmIntent_New(ArmIntent *a) {
  a->generation = next_generation(a->generation);
  return a->generation;
}

uint32_t ArmIntent_OnEnable(ArmIntent *a, uint8_t enable) {
  if (enable && !a->enablePrev) {
    a->generation = next_generation(a->generation);
  }
  a->enablePrev = enable ? 1 : 0;
  return a->generation;
}
