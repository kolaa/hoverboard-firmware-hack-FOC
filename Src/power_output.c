#include "power_output.h"

void power_output_init(power_output_t *p) {
  p->state = POWER_OUTPUT_IDLE;
  p->generation = 0;
  p->armedGeneration = 0;
  p->prepared = 0;
  p->sawRightUpdate = 0;
  p->sawLeftUpdate = 0;
  p->chopping = 0;
  p->goodFrames = 0;
  p->rejects = 0;
  p->enables = 0;
  p->revokes = 0;
}

uint32_t power_output_request(power_output_t *p) {
  if (p->state == POWER_OUTPUT_IDLE) {
    p->generation++;
    p->state = POWER_OUTPUT_PREPARING;
    p->prepared = 0;
    p->sawRightUpdate = 0;
    p->sawLeftUpdate = 0;
    p->chopping = 0;
    p->goodFrames = 0;
  }
  return p->generation;
}

void power_output_revoke(power_output_t *p) {
  if (p->state != POWER_OUTPUT_IDLE || p->chopping) {
    p->generation++;          /* invalidate every outstanding decision */
    p->revokes++;
  }
  p->state = POWER_OUTPUT_IDLE;
  p->chopping = 0;
  p->goodFrames = 0;
  p->prepared = 0;
}

int power_output_generation_is_current(const power_output_t *p, uint32_t gen) {
  return gen == p->generation;
}

int power_output_is_armed(const power_output_t *p) { return p->state == POWER_OUTPUT_ARMED; }

power_output_state_t power_output_state(const power_output_t *p) { return p->state; }

/* Neutral is a REQUEST precondition, not a running condition: once the enable
 * is confirmed a non-neutral command must not revoke it. */
static int hard_ok(const power_output_inputs_t *in) {
  return in->armValid && in->inputsValid && in->noFault &&
         in->powerOk && in->adcFresh && in->calibrationDone && in->deadlineOk;
}

power_output_action_t power_output_step(power_output_t *p, const power_output_inputs_t *in,
                                        uint32_t gen, uint8_t rightUpdate, uint8_t leftUpdate) {
  if (gen != p->generation) {
    p->rejects++;
    return POWER_OUTPUT_INHIBIT;        /* stale decision, never apply it */
  }

  if (!hard_ok(in)) {
    if (p->state != POWER_OUTPUT_IDLE || p->chopping) {
      p->generation++;
      p->revokes++;
    }
    p->state = POWER_OUTPUT_IDLE;
    p->chopping = 0;
    p->goodFrames = 0;
    p->prepared = 0;
    p->rejects++;
    return POWER_OUTPUT_INHIBIT;
  }

  if (in->leftCurrent > in->currentLimit || in->rightCurrent > in->currentLimit) {
    p->chopping = 1;                   /* inhibit immediately */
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

void power_output_mark_armed(power_output_t *p, uint32_t gen) {
  if (gen != p->generation || p->state != POWER_OUTPUT_PREPARING) return;
  if (!p->sawRightUpdate || !p->sawLeftUpdate) return;   /* boundary not confirmed */
  p->state = POWER_OUTPUT_ARMED;
  p->armedGeneration = gen;
  p->enables++;
}
