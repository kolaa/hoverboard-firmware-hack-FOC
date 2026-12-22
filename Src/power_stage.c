#include "power_stage.h"

uint8_t power_stage_gate_off_level(power_stage_role_t role) {
  /* Independent per role: the two driver inputs are different nets. */
  return (role == POWER_STAGE_LOW_SIDE) ? POWER_STAGE_LS_GATE_OFF_LEVEL
                                       : POWER_STAGE_HS_GATE_OFF_LEVEL;
}

uint8_t power_stage_timer_idle_raw(power_stage_role_t role) {
  /* setup.c: OCIdleState = RESET (OISx=0) for the high side,
   *          OCNIdleState = SET  (OISxN=1) for the low side. */
  return (role == POWER_STAGE_LOW_SIDE) ? 1u : 0u;
}

uint8_t power_stage_timer_idle_polarized(power_stage_role_t role) {
  /* setup.c: OCPolarity = HIGH (CCxP=0), OCNPolarity = LOW (CCxNP=1). */
  uint8_t inverted = (role == POWER_STAGE_LOW_SIDE) ? 1u : 0u;
  return power_stage_timer_idle_raw(role) ^ inverted;
}

int power_stage_idle_is_gate_off(power_stage_role_t role, int polarized) {
  uint8_t level = polarized ? power_stage_timer_idle_polarized(role)
                            : power_stage_timer_idle_raw(role);
  return level == power_stage_gate_off_level(role);
}

int power_stage_hardware_confirmed(void) { return POWER_STAGE_HW_CONFIRMED ? 1 : 0; }

power_stage_semantics_t power_stage_confirmed_semantics(void) {
  return (power_stage_semantics_t)POWER_STAGE_CONFIRMED_OUTPUT_SEMANTICS;
}

int power_stage_transition_proven_safe(power_stage_role_t role) {
  if (!power_stage_hardware_confirmed()) return 0;
  switch (power_stage_confirmed_semantics()) {
    case POWER_STAGE_SEMANTICS_RAW_OFF_STATE:
      return power_stage_idle_is_gate_off(role, 0);
    case POWER_STAGE_SEMANTICS_POLARITY_APPLIED:
      return power_stage_idle_is_gate_off(role, 1);
    default:
      return 0;   /* semantics not confirmed for this MCU */
  }
}

const char *power_stage_role_name(power_stage_role_t role) {
  return role == POWER_STAGE_LOW_SIDE ? "low-side" : "high-side";
}
