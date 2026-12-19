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
  in.armAllowed     = 1;
  return in;
}

/* Same as the firmware main loop: when the module asks for a neutral reset,
 * discard the confirmation and start a new sequence; when it re-arms, clear
 * the emergency latch. */
static ControlSafetyOutput step(ControlSafety *cs, ControlSafetyInput *in) {
  ControlSafetyOutput out = ControlSafety_Update(cs, in);
  if (out.resetNeutral) {
    in->neutralFrames  = 0;
    in->neutralStartMs = in->nowMs;
  }
  if (out.rearmed) {
    in->timeoutLatched = 0;
  }
  return out;
}

int main(void) {
  ControlSafety cs;
  ControlSafetyOutput out;

  // 1. Boot without any UART data: motors must stay disabled
  ControlSafety_Init(&cs);
  {
    ControlSafetyInput in = {0};
    in.nowMs = 100;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    CHECK(out.state == CS_COMM_LOST);
  }

  // 2. Valid data but non-zero command
  {
    ControlSafetyInput in = neutralInput(200);
    in.neutralFrames = 0;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 3. A single neutral packet is not enough
  {
    ControlSafetyInput in = neutralInput(300);
    in.neutralFrames = 1;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 4. Three neutral packets but less than 100 ms
  {
    ControlSafetyInput in = neutralInput(400);
    in.neutralStartMs = 400 - 30;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 5. Neutral for 100 ms with enough frames -> armed
  {
    ControlSafetyInput in = neutralInput(500);
    out = step(&cs, &in);
    CHECK(out.armed == 1);
    CHECK(out.rearmed == 1);
    CHECK(out.state == CS_RUNNING);
  }

  // 6. Running: a non-neutral frame does not stop the motors by itself
  {
    ControlSafetyInput in = neutralInput(600);
    in.neutralFrames = 0;
    in.motorEnabled  = 1;
    out = step(&cs, &in);
    CHECK(out.armed == 1);
  }

  // 7. Communication loss: emergency disable
  {
    ControlSafetyInput in = neutralInput(700);
    in.motorEnabled = 1;
    in.commandFresh = 0;           // stale command (> timeout)
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    CHECK(out.state != CS_RUNNING);
  }

  // 8. Communication back but with a non-neutral command: still disabled
  {
    ControlSafetyInput in = neutralInput(800);
    in.neutralFrames = 0;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 9. Confirmed neutral again -> armed
  {
    ControlSafetyInput in = neutralInput(1000);
    out = step(&cs, &in);
    CHECK(out.armed == 1);
  }

  // 10. Motor error blocks arming
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(1100);
    in.errCode = 1;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 11. Power button held blocks arming
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(1200);
    in.buttonInhibit = 1;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 12. Latch while RUNNING with a fresh command: must leave RUNNING and reset neutral
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(1200);
    out = step(&cs, &in);
    CHECK(out.armed == 1);                       // now RUNNING
    in.motorEnabled   = 1;
    in.nowMs          = 1300;
    in.timeoutLatched = 1;                       // FOC latched the timeout
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    CHECK(out.state == CS_WAIT_NEUTRAL);
    CHECK(out.resetNeutral == 1);

    // 13. Continue with 50 neutral frames: exactly one re-arm, latch cleared by the caller
    int rearmed = 0;
    for (int k = 1; k <= 50; k++) {
      in.nowMs         = 1300 + (uint32_t)k * 10;
      in.neutralFrames = (uint16_t)k;
      out = step(&cs, &in);
      rearmed += out.rearmed;
    }
    CHECK(rearmed == 1);
    CHECK(out.armed == 1);

    // 13b. A new latch set immediately after arming must be treated as new:
    //      neutral confirmation is dropped again, no arming with old frames
    in.timeoutLatched = 1;                      // set before the next Update call
    in.nowMs         += 10;
    out = step(&cs, &in);
    CHECK(out.resetNeutral == 1);
    CHECK(out.armed == 0);
  }

  // 14. Repeated communication loss right after re-arming
  {
    ControlSafetyInput in = neutralInput(1900);
    in.motorEnabled = 1;
    in.nowMs        = 2000;
    in.commandFresh = 0;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    in.commandFresh  = 1;
    in.neutralFrames = 0;                       // no new neutral sequence yet
    in.nowMs         = 2010;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 15. Second fault during the neutral confirmation resets it
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(5000);
    in.timeoutLatched = 1;
    out = step(&cs, &in);                       // latch observed, neutral reset at 5000
    CHECK(out.resetNeutral == 1);
    in.nowMs         = 5050;
    in.neutralFrames = 3;                      // 50 ms only
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    in.nowMs         = 5060;
    in.commandFresh  = 0;                      // communication lost again
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    in.nowMs         = 5070;
    in.commandFresh  = 1;
    in.neutralFrames = 0;                      // firmware reset the confirmation
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 16. Motor error at the communication recovery -> blocked
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(6000);
    in.timeoutLatched = 1;
    in.errCode = 1;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 17. HAL_GetTick wrap-around
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(0x00000010);   // wrapped
    in.neutralStartMs = 0xFFFFFF00;                      // 0x110 ms earlier (mod 2^32)
    out = step(&cs, &in);
    CHECK(out.armed == 1);
  }

  // 18. Enabled externally but no confirmation: it must not arm silently
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = {0};
    in.nowMs = 2000;
    in.inputValid = 1;
    in.commandFresh = 1;
    in.motorEnabled = 1;          // inconsistency (e.g. after a button poweroff)
    in.neutralFrames = 0;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
  }

  // 20. Explicit ARM gate: without ARM nothing is enabled, with ARM neutral arms
  {
    ControlSafety_Init(&cs);
    ControlSafetyInput in = neutralInput(7000);
    in.armAllowed = 0;
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    in.armAllowed = 1;
    out = step(&cs, &in);
    CHECK(out.armed == 1);
  }

  // 21. DISARM while running revokes the permission immediately
  {
    ControlSafetyInput in = neutralInput(7100);
    in.motorEnabled = 1;
    in.armAllowed = 0;                  // DISARM
    out = step(&cs, &in);
    CHECK(out.armed == 0);
    CHECK(out.state != CS_RUNNING);
  }

  if (failures == 0) {
    printf("control_safety: all tests passed\n");
    return 0;
  }
  printf("control_safety: %d failure(s)\n", failures);
  return 1;
}
