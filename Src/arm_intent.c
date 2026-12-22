#include "arm_intent.h"

static uint32_t next_generation(uint32_t g) {
  /* No wrap: a wrapped value would be rejected by the monotonic owner and
   * could alias an old intent. Exhaustion is a permanent, fail-safe refusal. */
  if (g == 0xFFFFFFFFu) return 0xFFFFFFFFu;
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

int ArmIntent_Exhausted(const ArmIntent *a) { return a->generation == 0xFFFFFFFFu; }

uint32_t ArmIntent_OnEnable(ArmIntent *a, uint8_t enable) {
  if (enable && !a->enablePrev) {
    a->generation = next_generation(a->generation);
  }
  a->enablePrev = enable ? 1 : 0;
  return a->generation;
}
