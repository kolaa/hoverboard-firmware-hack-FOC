/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Motor arming safety state machine.
  */

#include "control_safety.h"

void ControlSafety_Init(ControlSafety *cs) {
  cs->state    = CS_WAIT_NEUTRAL;
  cs->latchMs  = 0;
  cs->latchSeen = 0;
}

ControlSafetyOutput ControlSafety_Update(ControlSafety *cs, const ControlSafetyInput *in) {
  ControlSafetyOutput out;

  /* Remember when the emergency latch appeared: a neutral sequence that
   * started before it must never be reused for re-arming. */
  if (in->timeoutLatched) {
    if (!cs->latchSeen) {
      cs->latchSeen = 1;
      cs->latchMs   = in->nowMs;
    }
  } else {
    cs->latchSeen = 0;
  }

  /* Communication loss has its own state, then neutral is required again */
  if (!in->inputValid) {
    cs->state = CS_COMM_LOST;
  } else if (cs->state == CS_COMM_LOST) {
    cs->state = CS_WAIT_NEUTRAL;
  }

  /* Anything that forbids driving requires a fresh neutral confirmation.
   * Note: the latch does not block the confirmation itself, otherwise it
   * could never be cleared (re-arm is what clears it in the caller). */
  if ((in->errCode || in->buttonInhibit || !in->commandFresh) &&
      cs->state != CS_COMM_LOST) {
    cs->state = CS_WAIT_NEUTRAL;
  }
  /* The motor was disabled by someone else (button, error, ...) */
  if (cs->state == CS_RUNNING && !in->motorEnabled) {
    cs->state = CS_WAIT_NEUTRAL;
  }

  /* A neutral sequence started after the emergency latch is required */
  uint8_t neutralAfterLatch = 1;
  if (in->timeoutLatched) {
    neutralAfterLatch = ((int32_t)(in->neutralStartMs - cs->latchMs) >= 0) ? 1 : 0;
  }

  /* Arm only with valid data, a fresh command and a confirmed neutral input */
  if (cs->state == CS_WAIT_NEUTRAL &&
      in->inputValid && in->commandFresh && !in->errCode && !in->buttonInhibit &&
      neutralAfterLatch &&
      in->neutralFrames >= CS_NEUTRAL_MIN_FRAMES &&
      (uint32_t)(in->nowMs - in->neutralStartMs) >= CS_NEUTRAL_MIN_MS) {
    cs->state = CS_RUNNING;
    out.rearmed = 1;
  } else {
    out.rearmed = 0;
  }

  out.state = cs->state;
  out.armed = (cs->state == CS_RUNNING) ? 1 : 0;
  return out;
}
