/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * ARM/DISARM session handling.
  */

#include "arm_session.h"

void ArmSession_Init(ArmSession *s) {
  s->activeSession = 0;
  s->lastSequence  = 0;
  s->sessionValid  = 0;
}

ArmDecision ArmSession_Handle(ArmSession *s, const ArmRequest *req) {
  ArmDecision d;
  d.disarm     = 0;
  d.armGranted = 0;
  d.result     = ARM_RESULT_OK;
  d.reason     = ARM_REASON_NONE;

  if (req->command == ARM_CMD_DISARM) {
    /* Idempotent: a valid DISARM always disables. It never rolls back the
     * active session (monotonic sessions, signed comparison). */
    d.disarm = 1;
    if (!s->sessionValid || (int16_t)(req->session - s->activeSession) > 0) {
      s->activeSession = req->session;
      s->lastSequence  = req->sequence;
      s->sessionValid  = 1;
    } else if (req->session == s->activeSession &&
               (int16_t)(req->sequence - s->lastSequence) > 0) {
      s->lastSequence = req->sequence;
    }
    return d;
  }

  if (req->command != ARM_CMD_ARM) {
    d.result = ARM_RESULT_REJECTED;
    d.reason = ARM_REASON_BAD_COMMAND;
    return d;
  }

  /* ARM only from the established session and with a newer sequence */
  if (!s->sessionValid || req->session != s->activeSession ||
      (int16_t)(req->sequence - s->lastSequence) <= 0) {
    d.result = ARM_RESULT_REJECTED;
    d.reason = ARM_REASON_STALE;
    return d;
  }

  if (req->motorFault) {
    d.result = ARM_RESULT_REJECTED;
    d.reason = ARM_REASON_MOTOR_FAULT;
  } else if (req->buttonInhibit) {
    d.result = ARM_RESULT_REJECTED;
    d.reason = ARM_REASON_BUTTON;
  } else if (!req->inputValid) {
    d.result = ARM_RESULT_REJECTED;
    d.reason = ARM_REASON_NO_INPUT;
  } else if (!req->neutral) {
    d.result = ARM_RESULT_REJECTED;
    d.reason = ARM_REASON_NOT_NEUTRAL;
  } else {
    s->lastSequence = req->sequence;
    d.armGranted = 1;
  }
  return d;
}
