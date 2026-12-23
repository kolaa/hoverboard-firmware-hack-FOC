/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * ARM/DISARM session handling. Pure C (no HAL dependency) so it can be
  * tested on a PC.
  */

#ifndef ARM_SESSION_H
#define ARM_SESSION_H

#include <stdint.h>

// ARM/DISARM protocol (ROS2 driver <-> firmware)
#define ARM_CMD_FRAME             0xABC0
#define ARM_STATUS_FRAME          0xABC1
#define ARM_PROTO_VERSION         1
#define ARM_CMD_DISARM            0
#define ARM_CMD_ARM               1
#define ARM_STATE_DISARMED        0
#define ARM_STATE_WAIT_NEUTRAL    1
#define ARM_STATE_ARMED           2
#define ARM_RESULT_OK             0
#define ARM_RESULT_REJECTED       1
#define ARM_REASON_NONE           0
#define ARM_REASON_NOT_NEUTRAL    1
#define ARM_REASON_MOTOR_FAULT    2
#define ARM_REASON_STALE          3
#define ARM_REASON_BAD_COMMAND    4
#define ARM_REASON_BUTTON         5   /* reserved: power button input removed */
#define ARM_REASON_EMERGENCY      6
#define ARM_REASON_NO_INPUT       7
#define ARM_REASON_CONFIG         8   /* no valid configuration snapshot */

typedef struct {
  uint16_t activeSession;
  uint16_t lastSequence;
  uint8_t  sessionValid;
} ArmSession;

typedef struct {
  uint16_t session;
  uint16_t sequence;
  uint8_t  command;        // ARM_CMD_ARM / ARM_CMD_DISARM
  uint8_t  motorFault;
  uint8_t  inputValid;     // fresh command, no timeout
  uint8_t  neutral;        // current command is neutral
} ArmRequest;

typedef struct {
  uint8_t disarm;        // 1: disable the motors (always safe, also for stale DISARM)
  uint8_t armGranted;    // 1: ARM accepted
  uint8_t result;        // ARM_RESULT_*
  uint8_t reason;        // ARM_REASON_*
} ArmDecision;

void ArmSession_Init(ArmSession *s);
ArmDecision ArmSession_Handle(ArmSession *s, const ArmRequest *req);

#endif  // ARM_SESSION_H
