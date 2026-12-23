/*
 * Debounce for restoring work after a power dip. A runtime power fault must
 * keep the bridges inhibited; once the supply has been continuously stable for
 * the hold interval, the firmware can perform a clean reset and return to the
 * normal DISARMED startup state.
 */
#ifndef POWER_RECOVERY_H
#define POWER_RECOVERY_H

#include <stdint.h>

typedef struct {
  uint32_t stableSinceMs;
  uint8_t tracking;
} power_recovery_t;

void power_recovery_init(power_recovery_t *r);
int power_recovery_update(power_recovery_t *r, int supplyStable,
                          uint32_t nowMs, uint32_t holdMs);

#endif /* POWER_RECOVERY_H */
