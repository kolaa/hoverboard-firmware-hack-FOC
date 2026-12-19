/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Motor arming safety state machine.
  */

#include "control_safety.h"

void ControlSafety_Init(ControlSafety *cs) {
  cs->state = CS_WAIT_NEUTRAL;
}

ControlSafetyOutput ControlSafety_Update(ControlSafety *cs, const ControlSafetyInput *in) {
  ControlSafetyOutput out;

  /* Communication loss has its own state, then neutral is required again */
  if (!in->inputValid) {
    cs->state = CS_COMM_LOST;
  } else if (cs->state == CS_COMM_LOST) {
    cs->state = CS_WAIT_NEUTRAL;
  }

  /* Anything that forbids driving requires a fresh neutral confirmation */
  if ((in->errCode || in->buttonInhibit || in->timeoutLatched || !in->commandFresh) &&
      cs->state != CS_COMM_LOST) {
    cs->state = CS_WAIT_NEUTRAL;
  }
  /* The motor was disabled by someone else (button, error, ...) */
  if (cs->state == CS_RUNNING && !in->motorEnabled) {
    cs->state = CS_WAIT_NEUTRAL;
  }

  /* Arm only with valid data, a fresh command and a confirmed neutral input */
  if (cs->state == CS_WAIT_NEUTRAL &&
      in->inputValid && in->commandFresh && !in->errCode && !in->buttonInhibit &&
      !in->timeoutLatched &&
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
