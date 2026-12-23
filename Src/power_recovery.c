#include "power_recovery.h"

void power_recovery_init(power_recovery_t *r) {
  if (!r) return;
  r->stableSinceMs = 0u;
  r->tracking = 0u;
}

int power_recovery_update(power_recovery_t *r, int supplyStable,
                          uint32_t nowMs, uint32_t holdMs) {
  if (!r) return 0;
  if (!supplyStable) {
    r->tracking = 0u;
    return 0;
  }
  if (!r->tracking) {
    r->tracking = 1u;
    r->stableSinceMs = nowMs;
    return holdMs == 0u;
  }
  return (uint32_t)(nowMs - r->stableSinceMs) >= holdMs;
}
