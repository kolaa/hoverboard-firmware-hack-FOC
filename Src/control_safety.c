/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Motor arming safety state machine.
  */

#include "control_safety.h"

void ControlSafety_Init(ControlSafety *cs) {
  cs->state     = CS_WAIT_NEUTRAL;
  cs->latchSeen = 0;
}

ControlSafetyOutput ControlSafety_Update(ControlSafety *cs, const ControlSafetyInput *in) {
  ControlSafetyOutput out;

  out.rearmed      = 0;
  out.resetNeutral = 0;

  /* A new emergency latch invalidates any neutral confirmation collected so
   * far. The caller resets its frame counter when resetNeutral is returned. */
  if (in->timeoutLatched) {
    if (!cs->latchSeen) {
      cs->latchSeen    = 1;
      out.resetNeutral = 1;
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
   * The latch does not block the confirmation itself, otherwise it could
   * never be cleared (re-arm is what clears it in the caller). */
  if ((in->errCode || in->buttonInhibit || in->timeoutLatched ||
       !in->commandFresh || !in->armAllowed) &&
      cs->state != CS_COMM_LOST) {
    cs->state = CS_WAIT_NEUTRAL;
  }
  /* The motor was disabled by someone else (button, error, ...) */
  if (cs->state == CS_RUNNING && !in->motorEnabled) {
    cs->state = CS_WAIT_NEUTRAL;
  }

  /* Arm only with valid data, a fresh command and a confirmed neutral input.
   * Never in the same call that requested the neutral reset. */
  if (!out.resetNeutral &&
      cs->state == CS_WAIT_NEUTRAL &&
      in->inputValid && in->commandFresh && !in->errCode && !in->buttonInhibit &&
      in->armAllowed &&
      in->neutralFrames >= CS_NEUTRAL_MIN_FRAMES &&
      (uint32_t)(in->nowMs - in->neutralStartMs) >= CS_NEUTRAL_MIN_MS) {
    cs->state = CS_RUNNING;
    cs->latchSeen = 0;      // a new latch right after arming must be treated as new
    out.rearmed = 1;
  }

  out.state = cs->state;
  out.armed = (cs->state == CS_RUNNING) ? 1 : 0;
  return out;
}
