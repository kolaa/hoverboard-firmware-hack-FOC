// Host test for the ARM/DISARM session handling (no HAL needed).
// Build & run: gcc -I Inc test/arm_session_test.c Src/arm_session.c -o test/arm_session_test.exe && test/arm_session_test.exe
#include <stdio.h>

#include "arm_session.h"

static int failures = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
      failures++;                                                          \
    }                                                                      \
  } while (0)

static ArmRequest neutral_req(uint16_t session, uint16_t seq, uint8_t cmd) {
  ArmRequest r;
  r.session       = session;
  r.sequence      = seq;
  r.command       = cmd;
  r.motorFault    = 0;
  r.buttonInhibit = 0;
  r.inputValid    = 1;
  r.neutral       = 1;
  return r;
}

static ArmDecision handle(ArmSession *s, uint16_t session, uint16_t seq, uint8_t cmd) {
  ArmRequest r = neutral_req(session, seq, cmd);
  return ArmSession_Handle(s, &r);
}

int main(void) {
  ArmSession s;
  ArmDecision d;

  // 1. ARM before any DISARM: no established session -> rejected
  ArmSession_Init(&s);
  d = handle(&s, 1, 1, ARM_CMD_ARM);
  CHECK(d.armGranted == 0);
  CHECK(d.result == ARM_RESULT_REJECTED);
  CHECK(d.reason == ARM_REASON_STALE);

  // 2. DISARM establishes the session
  d = handle(&s, 1, 1, ARM_CMD_DISARM);
  CHECK(d.disarm == 1);
  CHECK(s.sessionValid == 1);
  CHECK(s.activeSession == 1);

  // 3. ARM from the session with a newer sequence -> granted
  d = handle(&s, 1, 2, ARM_CMD_ARM);
  CHECK(d.armGranted == 1);
  CHECK(d.result == ARM_RESULT_OK);

  // 4. Duplicate ARM (same sequence) -> rejected
  d = handle(&s, 1, 2, ARM_CMD_ARM);
  CHECK(d.armGranted == 0);
  CHECK(d.reason == ARM_REASON_STALE);

  // 5. Stale DISARM still disarms, but does not roll back the session
  d = handle(&s, 1, 1, ARM_CMD_DISARM);   // seq older
  CHECK(d.disarm == 1);
  CHECK(s.activeSession == 1);
  CHECK(s.lastSequence == 2);                                     // unchanged
  d = handle(&s, 1, 3, ARM_CMD_ARM);
  CHECK(d.armGranted == 1);

  // 6. A newer session DISARM takes over, then an ARM from the old session is rejected
  d = handle(&s, 2, 1, ARM_CMD_DISARM);
  CHECK(d.disarm == 1);
  CHECK(s.activeSession == 2);
  d = handle(&s, 1, 4, ARM_CMD_ARM);      // old session
  CHECK(d.armGranted == 0);
  CHECK(d.reason == ARM_REASON_STALE);

  // 7. ARM is rejected when not neutral, retry after neutral works
  d = handle(&s, 2, 2, ARM_CMD_ARM);
  CHECK(d.armGranted == 1);
  ArmRequest r = neutral_req(2, 3, ARM_CMD_ARM);
  r.neutral = 0;
  d = ArmSession_Handle(&s, &r);
  CHECK(d.armGranted == 0);
  CHECK(d.reason == ARM_REASON_NOT_NEUTRAL);
  d = handle(&s, 2, 4, ARM_CMD_ARM);
  CHECK(d.armGranted == 1);

  // 8. Motor fault / button / no input are reported
  r = neutral_req(2, 5, ARM_CMD_ARM); r.motorFault = 1;
  d = ArmSession_Handle(&s, &r);
  CHECK(d.reason == ARM_REASON_MOTOR_FAULT);
  r = neutral_req(2, 5, ARM_CMD_ARM); r.buttonInhibit = 1;
  d = ArmSession_Handle(&s, &r);
  CHECK(d.reason == ARM_REASON_BUTTON);
  r = neutral_req(2, 5, ARM_CMD_ARM); r.inputValid = 0;
  d = ArmSession_Handle(&s, &r);
  CHECK(d.reason == ARM_REASON_NO_INPUT);

  // 9. Sequence wrap-around
  ArmSession_Init(&s);
  d = handle(&s, 1, 0xFFFE, ARM_CMD_DISARM);
  CHECK(d.disarm == 1);
  d = handle(&s, 1, 1, ARM_CMD_ARM);
  CHECK(d.armGranted == 1);

  // 10. Session wrap-around (monotonic with wrap)
  ArmSession_Init(&s);
  d = handle(&s, 0xFFF0, 1, ARM_CMD_DISARM);
  CHECK(s.activeSession == 0xFFF0);
  d = handle(&s, 0x0010, 1, ARM_CMD_DISARM);
  CHECK(s.activeSession == 0x0010);

  // 11. Unknown command
  ArmSession_Init(&s);
  (void)handle(&s, 1, 1, ARM_CMD_DISARM);
  d = handle(&s, 1, 2, 42);
  CHECK(d.result == ARM_RESULT_REJECTED);
  CHECK(d.reason == ARM_REASON_BAD_COMMAND);

  if (failures == 0) {
    printf("arm_session: all tests passed\n");
    return 0;
  }
  printf("arm_session: %d failure(s)\n", failures);
  return 1;
}
