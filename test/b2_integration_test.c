/*
 * B2-09 integration harness: ControlSafety_Update -> main request publication
 * (logical ARM generation) -> power_output request -> FOC predicate/step ->
 * the ARM status function used by armStateNow().
 *
 * Events are injected at operation boundaries. No hardware.
 */
#include <stdio.h>
#include <string.h>
#include "control_safety.h"
#include "power_output.h"
#include "board_safety.h"
#include "arm_session.h"
#include "arm_intent.h"

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

static ControlSafety cs;
static power_output_t po;
static uint32_t nowMs;
static ArmIntent intent;
static int enable;

static ControlSafetyOutput update(int neutralFrames, int armAllowed, int button,
                                  int timeout, int err, int inputValid, int cmdFresh) {
  ControlSafetyInput in;
  memset(&in, 0, sizeof(in));
  in.nowMs = nowMs;
  in.inputValid = inputValid;
  in.commandFresh = cmdFresh;
  in.errCode = err;
  in.buttonInhibit = button;
  in.timeoutLatched = timeout;
  in.motorEnabled = enable;
  in.neutralFrames = neutralFrames;
  in.neutralStartMs = 1000;
  in.armAllowed = armAllowed;
  return ControlSafety_Update(&cs, &in);
}

static void publish(int armed) {
  enable = board_safety_allow_enable(armed);
  /* Same intent source as the firmware for non-serial variants. */
  ArmIntent_OnEnable(&intent, (uint8_t)enable);
  power_output_set_arm_generation(&po, ArmIntent_Current(&intent));
  if (enable) (void)power_output_request(&po);
  else        power_output_revoke(&po);
}

static power_output_action_t foc_step(int neutral, int powerOk) {
  power_output_inputs_t in;
  memset(&in, 0, sizeof(in));
  in.armValid = enable;
  in.neutralFresh = neutral;
  in.inputsValid = 1;
  in.noFault = 1;
  in.powerOk = powerOk;
  in.adcFresh = 1;
  in.calibrationDone = 1;
  in.deadlineOk = 1;
  in.leftCurrent = 10;
  in.rightCurrent = 10;
  in.currentLimit = 100;
  return power_output_step(&po, &in, po.generation, 1, 1);
}

static uint8_t status(void) {
  return power_output_arm_status((uint8_t)enable, 1, power_output_is_armed(&po));
}

int main(void) {
  nowMs = 2000;
  board_safety_init();
  expect(board_safety_authorize_startup() == 1, "clean board authorization");
  ControlSafety_Init(&cs);
  ArmIntent_Init(&intent);
  power_output_init(&po);

  /* Neutral confirmed + explicit ARM -> ControlSafety armed. */
  ControlSafetyOutput so = update(10, 1, 0, 0, 0, 1, 1);
  expect(so.armed == 1 && so.rearmed == 1, "ControlSafety arms after neutral");
  publish(so.armed);

  expect(status() == ARM_STATE_WAIT_NEUTRAL, "ArmStatusWaitsForHardwareConfirmation");
  expect(foc_step(1, 1) == POWER_OUTPUT_PREPARE, "FOC prepares the first enable");
  expect(status() == ARM_STATE_WAIT_NEUTRAL, "still waiting during preparation");

  /* A pending protective event between the generation check and the MOE
   * write: the old decision must not arm. */
  power_output_revoke(&po);
  expect(foc_step(1, 1) == POWER_OUTPUT_INHIBIT, "stale decision inhibited");
  expect(status() == ARM_STATE_WAIT_NEUTRAL, "no premature ARMED after revoke");

  /* New intent, successful preparation. */
  publish(0);                       /* one loop with no permission */
  so = update(10, 1, 0, 0, 0, 1, 1);
  publish(so.armed);
  expect(foc_step(1, 1) == POWER_OUTPUT_PREPARE, "prepare");
  expect(foc_step(1, 1) == POWER_OUTPUT_CONFIRM, "confirm");
  power_output_mark_armed(&po, po.generation);
  expect(status() == ARM_STATE_ARMED, "ARMED only after owner confirmation");

  /* Non-neutral command: neutral is a request precondition only. */
  expect(foc_step(0, 1) == POWER_OUTPUT_HOLD, "non-neutral keeps the ARM");

  /* PVD dip between main checks: latch and revoke, same ARM intent cannot
   * re-arm after power returns. */
  board_safety_latch(BOARD_DIAG_POWER_UNSTABLE);
  publish(0);
  expect(power_output_is_armed(&po) == 0, "PvdDipBetweenMainChecksCannotRearm: revoked");
  expect(board_safety_authorize_startup() == 0, "power fault cannot be re-authorized");
  expect(foc_step(1, 1) == POWER_OUTPUT_INHIBIT, "no re-arm after a power dip");

  /* Button inhibit cancels a pending enable and neutral is required again. */
  board_safety_init();
  board_safety_authorize_startup();
  power_output_init(&po);
  ControlSafety_Init(&cs);
  ArmIntent_Init(&intent);
  enable = 0;
  so = update(10, 1, 0, 0, 0, 1, 1);
  publish(so.armed);
  expect(foc_step(1, 1) == POWER_OUTPUT_PREPARE, "button test preparing");
  so = update(10, 1, 1, 0, 0, 1, 1);   /* button pressed */
  expect(so.armed == 0, "button drops the ARM");
  publish(so.armed);
  expect(!power_output_is_armed(&po), "button change cancels the pending enable");

  /* Non-serial profile: the ARM command is never available, the enable edge
   * alone must create an intent that reaches ARMED. */
  board_safety_init();
  board_safety_authorize_startup();
  ControlSafety_Init(&cs);
  ArmIntent_Init(&intent);
  power_output_init(&po);
  enable = 0;
  nowMs += 10;
  so = update(10, 1, 0, 0, 0, 1, 1);
  publish(so.armed);
  (void)foc_step(1, 1);
  (void)foc_step(1, 1);
  power_output_mark_armed(&po, po.generation);
  expect(status() == ARM_STATE_ARMED, "non-serial variant reaches ARMED without an ARM command");

  printf(failures ? "b2_integration: %d failure(s)\n" : "b2_integration: all tests passed\n", failures);
  return failures ? 1 : 0;
}
