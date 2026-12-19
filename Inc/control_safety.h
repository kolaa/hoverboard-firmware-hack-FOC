/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Motor arming safety state machine. Pure C (no HAL dependency) so that it
  * can be tested on a PC.
  */

#ifndef CONTROL_SAFETY_H
#define CONTROL_SAFETY_H

#include <stdint.h>

#define CS_NEUTRAL_MIN_FRAMES  3      // consecutive neutral frames required to arm
#define CS_NEUTRAL_MIN_MS      100    // neutral time required to arm

typedef enum {
  CS_WAIT_NEUTRAL = 0,
  CS_RUNNING,
  CS_COMM_LOST
} cs_state_t;

typedef struct {
  cs_state_t state;
  uint8_t    latchSeen;    // emergency latch already observed
} ControlSafety;

typedef struct {
  uint32_t nowMs;           // HAL_GetTick()
  uint8_t  inputValid;      // all input timeout flags clear
  uint8_t  commandFresh;    // last valid command younger than the control timeout
  uint8_t  errCode;         // motor error
  uint8_t  buttonInhibit;    // power button sequence in progress
  uint8_t  timeoutLatched;  // emergency control timeout latched
  uint8_t  armAllowed;      // explicit ARM received (always 1 if not required)
  uint8_t  motorEnabled;    // current motor enable state
  uint16_t neutralFrames;   // consecutive neutral frames
  uint32_t neutralStartMs;  // tick of the first frame of the neutral sequence
} ControlSafetyInput;

typedef struct {
  cs_state_t state;
  uint8_t    armed;        // motors may run
  uint8_t    rearmed;      // arming transition: clear the latch, beep, reset command chain
  uint8_t    resetNeutral; // latch appeared: caller must discard the neutral confirmation
} ControlSafetyOutput;

void ControlSafety_Init(ControlSafety *cs);
ControlSafetyOutput ControlSafety_Update(ControlSafety *cs, const ControlSafetyInput *in);

#endif  // CONTROL_SAFETY_H
