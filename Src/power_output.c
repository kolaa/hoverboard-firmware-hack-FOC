#include "power_output.h"
#include "arm_session.h"

static void revoke_internal(power_output_t *p) {
  if (p->offCause == POWER_OFF_CAUSE_NONE || p->offCause == POWER_OFF_CAUSE_CURRENT_LIMIT) {
    p->offCause = POWER_OFF_CAUSE_REVOKED;
  }
  if (p->armGeneration > p->revokedThrough) p->revokedThrough = p->armGeneration;
  if (p->state != POWER_OUTPUT_IDLE || p->chopping) {
    if (p->generation != 0xFFFFFFFFu) p->generation++;   /* invalidate decisions */
    p->revokes++;
  }
  p->state = POWER_OUTPUT_IDLE;
  p->chopping = 0;
  p->goodFrames = 0;
  p->prepared = 0;
  p->armBound = 0;
}

power_off_cause_t power_output_off_cause(const power_output_t *p) {
  return (power_off_cause_t)p->offCause;
}

/* Cause priority: a hardware error is never overwritten by an ordinary
 * current limit or a later, weaker classification. */
static int cause_is_hardware(uint8_t c) {
  return c == POWER_OFF_CAUSE_HARDWARE_FAULT || c == POWER_OFF_CAUSE_UNEXPECTED;
}

void power_output_note_unexpected(power_output_t *p, power_off_cause_t cause) {
  revoke_internal(p);
  if (p->offCause == POWER_OFF_CAUSE_HARDWARE_FAULT) return;   /* keep the strongest */
  p->offCause = (uint8_t)cause;
}

void power_output_note_restored(power_output_t *p) {
  if (p->state == POWER_OUTPUT_ARMED) p->offCause = POWER_OFF_CAUSE_NONE;
}

void power_output_note_current_limit(power_output_t *p) {
  if (cause_is_hardware(p->offCause)) return;   /* do not mask a hardware fault */
  p->offCause = POWER_OFF_CAUSE_CURRENT_LIMIT;
  p->chopping = 1;
  p->goodFrames = 0;
}

void power_output_init(power_output_t *p) {
  p->state = POWER_OUTPUT_IDLE;
  p->generation = 0;
  p->armedGeneration = 0;
  p->armGeneration = 0;
  p->requestArmGeneration = 0;
  p->revokedThrough = 0;
  p->armBound = 0;
  p->exhausted = 0;
  p->prepared = 0;
  p->sawRightUpdate = 0;
  p->sawLeftUpdate = 0;
  p->chopping = 0;
  p->offCause = POWER_OFF_CAUSE_NONE;
  p->goodFrames = 0;
  p->rejects = 0;
  p->enables = 0;
  p->revokes = 0;
}

void power_output_set_arm_generation(power_output_t *p, uint32_t gen) {
  if (gen <= p->armGeneration) return;   /* monotonic: stale intents are ignored */
  /* A new logical ARM intent supersedes a pending/armed request. The old one
   * is fenced so it can never be applied again. */
  if (p->armBound) revoke_internal(p);
  p->armGeneration = gen;
}

uint32_t power_output_request(power_output_t *p) {
  if (p->state != POWER_OUTPUT_IDLE) {
    /* Idempotent only for the same ARM intent. */
    return (p->armBound && p->requestArmGeneration == p->armGeneration) ? p->generation : 0;
  }
  if (p->armGeneration == 0 || p->armGeneration <= p->revokedThrough) return 0;
  if (p->generation == 0xFFFFFFFFu) { p->exhausted = 1; return 0; }
  p->generation++;
  p->state = POWER_OUTPUT_PREPARING;
  p->armBound = 1;
  p->requestArmGeneration = p->armGeneration;
  p->prepared = 0;
  p->sawRightUpdate = 0;
  p->sawLeftUpdate = 0;
  p->chopping = 0;
  p->goodFrames = 0;
  return p->generation;
}

void power_output_revoke(power_output_t *p) {
  revoke_internal(p);
}

int power_output_generation_is_current(const power_output_t *p, uint32_t gen) {
  return p->armBound && p->armGeneration > p->revokedThrough && gen == p->generation;
}

int power_output_is_armed(const power_output_t *p) { return p->state == POWER_OUTPUT_ARMED; }

power_output_state_t power_output_state(const power_output_t *p) { return p->state; }

/* The ROS ARM state may only say ARMED once the MOE owner confirmed the
 * current generation. During preparation it reports WAIT_NEUTRAL. */
uint8_t power_output_arm_status(uint8_t enable, uint8_t armRequested, int ownerArmed) {
  if (enable && ownerArmed) return ARM_STATE_ARMED;
  if (enable || armRequested) return ARM_STATE_WAIT_NEUTRAL;
  return ARM_STATE_DISARMED;
}

/* Neutral is a REQUEST precondition, not a running condition: once the enable
 * is confirmed a non-neutral command must not revoke it. */
static int hard_ok(const power_output_inputs_t *in) {
  return in->armValid && in->inputsValid && in->noFault &&
         in->powerOk && in->adcFresh && in->calibrationDone && in->deadlineOk;
}

power_output_action_t power_output_step(power_output_t *p, const power_output_inputs_t *in,
                                        uint32_t gen, uint8_t rightUpdate, uint8_t leftUpdate) {
  if (gen != p->generation || !p->armBound || p->armGeneration <= p->revokedThrough) {
    p->rejects++;
    return POWER_OUTPUT_INHIBIT;        /* stale decision, never apply it */
  }

  if (!hard_ok(in)) {
    revoke_internal(p);
    p->rejects++;
    return POWER_OUTPUT_INHIBIT;
  }

  if (in->leftCurrent > in->currentLimit || in->rightCurrent > in->currentLimit) {
    p->chopping = 1;                   /* inhibit immediately */
    p->offCause = POWER_OFF_CAUSE_CURRENT_LIMIT;
    p->goodFrames = 0;
    return POWER_OUTPUT_INHIBIT;
  }

  if (p->chopping) {
    /* Asymmetric rule: allow only after the whole predicate was good again
     * on consecutive frames. The state (and ARM) is kept, but MOE stays off. */
    if (p->goodFrames < 2) p->goodFrames++;
    if (p->goodFrames < 2) {
      return (p->state == POWER_OUTPUT_PREPARING) ? POWER_OUTPUT_PREPARE : POWER_OUTPUT_INHIBIT;
    }
    p->chopping = 0;
  }

  if (p->state == POWER_OUTPUT_IDLE) {
    p->rejects++;
    return POWER_OUTPUT_INHIBIT;
  }

  if (p->state == POWER_OUTPUT_PREPARING) {
    /* A fresh neutral is required before the first enable. If it disappears
     * before confirmation, restart the boundary observation. */
    if (!in->neutralFresh) {
      p->sawRightUpdate = 0;
      p->sawLeftUpdate = 0;
      return POWER_OUTPUT_PREPARE;
    }
    /* Update flags of the pass that wrote the safe CCRs happened before the
     * write and are not proof of the transfer. */
    if (!p->prepared) {
      p->prepared = 1;
      return POWER_OUTPUT_PREPARE;
    }
    if (rightUpdate) p->sawRightUpdate = 1;
    if (leftUpdate) p->sawLeftUpdate = 1;
    if (!p->sawRightUpdate || !p->sawLeftUpdate) return POWER_OUTPUT_PREPARE;
    return POWER_OUTPUT_CONFIRM;
  }

  return POWER_OUTPUT_HOLD;
}

int power_output_moe_readback_ok(int wantOn, int rightMoe, int leftMoe) {
  return wantOn ? (rightMoe && leftMoe) : (!rightMoe && !leftMoe);
}

int power_output_deadline_ok(uint32_t elapsedCycles, uint32_t budgetCycles, uint32_t reserveCycles) {
  if (budgetCycles <= reserveCycles) return 0;   /* no positive margin */
  return elapsedCycles <= (budgetCycles - reserveCycles);
}

void power_output_mark_armed(power_output_t *p, uint32_t gen) {
  if (gen != p->generation || p->state != POWER_OUTPUT_PREPARING) return;
  if (!p->sawRightUpdate || !p->sawLeftUpdate) return;   /* boundary not confirmed */
  p->state = POWER_OUTPUT_ARMED;
  p->armedGeneration = gen;
  p->offCause = POWER_OFF_CAUSE_NONE;
  p->enables++;
}
