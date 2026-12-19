// Host test for the motor arming state machine (no HAL needed).
// Build & run: gcc -I Inc test/control_safety_test.c Src/control_safety.c -o test/control_safety_test.exe && test/control_safety_test.exe
#include <stdio.h>

#include "control_safety.h"

static int failures = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
      failures++;                                                          \
    }                                                                      \
  } while (0)

/* Valid input, neutral confirmed for 150 ms */
static ControlSafetyInput neutralInput(uint32_t now) {
  ControlSafetyInput in = {0};
  in.nowMs          = now;
  in.inputValid     = 1;
  in.commandFresh   = 1;
  in.neutralFrames  = 5;
  in.neutralStartMs = now - 150;
  return in;
}

int main(void) {
  ControlSafety cs;
  ControlSafetyOutput out;

  // 1. Boot without any UART data: motors must stay disabled
  ControlSafety_Init(&cs);
  {
    ControlSafetyInput in = {0};
    in.nowMs = 100;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
    CHECK(out.state == CS_COMM_LOST);
  }

  // 2. Valid data but non-zero command
  {
    ControlSafetyInput in = neutralInput(200);
    in.neutralFrames = 0;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 3. A single neutral packet is not enough
  {
    ControlSafetyInput in = neutralInput(300);
    in.neutralFrames = 1;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 4. Three neutral packets but less than 100 ms
  {
    ControlSafetyInput in = neutralInput(400);
    in.neutralStartMs = 400 - 30;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 5. Neutral for 100 ms with enough frames -> armed
  {
    ControlSafetyInput in = neutralInput(500);
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 1);
    CHECK(out.rearmed == 1);
    CHECK(out.state == CS_RUNNING);
  }

  // 6. Running: a non-neutral frame resets the confirmation, but keeps running
  {
    ControlSafetyInput in = neutralInput(600);
    in.neutralFrames = 0;
    in.motorEnabled  = 1;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 1);          // still running (no arming involved)
  }

  // 7. Communication loss: emergency disable, then neutral is required again
  {
    ControlSafetyInput in = neutralInput(700);
    in.motorEnabled = 1;
    in.commandFresh = 0;           // stale command (> timeout)
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
    CHECK(out.state != CS_RUNNING);
  }

  // 8. Communication back but with a non-neutral command: still disabled
  {
    ControlSafetyInput in = neutralInput(800);
    in.neutralFrames = 0;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 9. Confirmed neutral again -> armed
  {
    ControlSafetyInput in = neutralInput(1000);
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 1);
  }

  // 10. Motor error blocks arming
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(1100);
    in.errCode = 1;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 11. Power button held blocks arming
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(1200);
    in.buttonInhibit = 1;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 12. Timeout latch blocks arming until a confirmed neutral clears it
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(1300);
    in.timeoutLatched = 1;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
    in.timeoutLatched = 0;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 1);
    CHECK(out.rearmed == 1);
  }

  // 13. HAL_GetTick wrap-around
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(0x00000010);   // wrapped
    in.neutralStartMs = 0xFFFFFF00;                      // 0x110 ms earlier (mod 2^32)
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 1);
  }

  // 14. Enabled externally but module not running: it must not arm silently
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = {0};
    in.nowMs = 2000;
    in.inputValid = 1;
    in.commandFresh = 1;
    in.motorEnabled = 1;          // inconsistency (e.g. after a button poweroff)
    in.neutralFrames = 0;
    out = ControlSafety_Update(&cs, &in);
    CHECK(out.armed == 0);
  }

  if (failures == 0) {
    printf("control_safety: all tests passed\n");
    return 0;
  }
  printf("control_safety: %d failure(s)\n", failures);
  return 1;
}
