/*
 * Power-stage gate model.
 *
 * The MCU pin drives a gate-driver input; the driver input polarity belongs to
 * the board wiring and has not been measured yet. The timer idle level is a
 * separate fact: with MOE=0 and OSSI enabled the outputs follow OISx/OISxN,
 * and CCxP/CCxNP may or may not invert them in the off state. Both readings
 * are modelled here instead of freezing one assumption.
 *
 * Hardware acceptance stays closed until the schematic and measurements
 * confirm the driver polarity and the real gate voltages.
 */
#ifndef POWER_STAGE_H
#define POWER_STAGE_H

#include <stdint.h>

#ifndef POWER_STAGE_DRIVER_ACTIVE_HIGH
#define POWER_STAGE_DRIVER_ACTIVE_HIGH 1
#endif

#ifndef POWER_STAGE_HW_CONFIRMED
#define POWER_STAGE_HW_CONFIRMED 0
#endif

#define POWER_STAGE_GATE_OFF_LEVEL (POWER_STAGE_DRIVER_ACTIVE_HIGH ? 0u : 1u)

typedef enum {
  POWER_STAGE_HIGH_SIDE = 0,
  POWER_STAGE_LOW_SIDE  = 1
} power_stage_role_t;

/* Level on a driver input that keeps its switch off, per role. */
uint8_t power_stage_gate_off_level(power_stage_role_t role);

/* Timer idle value from OISx/OISxN (off state, MOE=0, OSSI=1). */
uint8_t power_stage_timer_idle_raw(power_stage_role_t role);

/* Same value if CCxP/CCxNP is applied in the off state. */
uint8_t power_stage_timer_idle_polarized(power_stage_role_t role);

int power_stage_idle_is_gate_off(power_stage_role_t role, int polarized);

/* 1 only if both idle interpretations keep the switch off AND the hardware
 * polarity has been confirmed. Currently always 0. */
int power_stage_transition_proven_safe(power_stage_role_t role);

int power_stage_hardware_confirmed(void);
const char *power_stage_role_name(power_stage_role_t role);

#endif /* POWER_STAGE_H */
