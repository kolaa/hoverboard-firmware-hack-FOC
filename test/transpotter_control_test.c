/*
 * B2-07/B2-16: behavioural Transpotter test with the real MOE owner runtime.
 * Compiled with -DVARIANT_TRANSPOTTER. The enable transition is the same
 * function main.c uses, so the intermediate range depends on the previous
 * enable exactly as in the firmware.
 */
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "board_safety.h"
#include "power_output.h"
#include "power_output_runtime.h"
#include "arm_intent.h"
#include "transpotter_control.h"

volatile int pwml;
volatile int pwmr;
uint8_t enable;

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

static ArmIntent intent;

static power_output_inputs_t owner_inputs(const TranspotterControlOutput *tco) {
  power_output_inputs_t in;
  memset(&in, 0, sizeof(in));
  in.armValid = enable;
  in.neutralFresh = tco->neutralEquivalent;
  in.inputsValid = 1;
  in.noFault = 1;
  in.powerOk = 1;
  in.adcFresh = 1;
  in.calibrationDone = 1;
  in.deadlineOk = 1;
  in.currentLimit = 100;
  return in;
}

static void owner_reset(void) {
  board_safety_init();
  board_safety_authorize_startup();
  model_reset();
  TIM1->ARR = TIM8->ARR = 2000;
  PowerOutput_Init();
  ArmIntent_Init(&intent);
  enable = 0;
}

/* One main-loop publication plus two FOC passes, like the firmware. */
static void apply(const TranspotterControlOutput *tco) {
  enable = Transpotter_NextEnable(enable, tco);
  ArmIntent_OnEnable(&intent, enable);
  PowerOutput_SetArmGeneration(ArmIntent_Current(&intent));
  if (enable) PowerOutput_Request(); else PowerOutput_Revoke();

  power_output_inputs_t in = owner_inputs(tco);
  model_timer_update_event(TIM1);
  model_timer_update_event(TIM8);
  PowerOutput_FocStep(&in);
  model_timer_update_event(TIM1);
  model_timer_update_event(TIM8);
  PowerOutput_FocStep(&in);
}

static TranspotterControlOutput evaluate(int32_t err, int timeout, int button, int latch) {
  TranspotterControlInput in = { err, (uint8_t)timeout, (uint8_t)button, (uint8_t)latch };
  TranspotterControlOutput out;
  Transpotter_Evaluate(&in, &out);
  return out;
}

int main(void) {
  owner_reset();

  /* Positive distance request. */
  TranspotterControlOutput tco = evaluate(100, 0, 0, 0);
  expect(tco.enable == 1 && tco.applyMotion == 1 && tco.neutralEquivalent == 1, "distance request is active");
  apply(&tco);
  expect(PowerOutput_Armed(), "TranspotterCanReachArmedAfterValidDistanceRequest");

  /* Button re-inhibits. */
  tco = evaluate(100, 0, 1, 0);
  expect(tco.enable == 0 && tco.applyMotion == 0, "button inhibits");
  apply(&tco);
  expect(!PowerOutput_Armed(), "button drops the ARM");

  /* Input loss: no enable and no neutral equivalent. */
  tco = evaluate(100, 1, 0, 0);
  expect(tco.enable == 0 && tco.neutralEquivalent == 0, "input loss inhibits and is not neutral");

  /* Re-inhibit when too far, then a new request can arm again. */
  owner_reset();
  tco = evaluate(-400, 0, 0, 0);
  expect(tco.enable == 0 && tco.applyMotion == 0, "far target re-inhibits");
  apply(&tco);
  expect(!PowerOutput_Armed(), "re-inhibit keeps the bridges off");
  tco = evaluate(100, 0, 0, 0);
  apply(&tco);
  expect(PowerOutput_Armed(), "a new valid distance request re-arms");

  /* B2-16 transition sequence: the previous enable is part of the state. */
  owner_reset();
  int errors[] = { 100, -100, -299, -300, -301, 100 };
  int expectedEnable[] = { 1, 1, 1, 0, 0, 1 };
  int expectedGenChanges[] = { 1, 0, 0, 0, 0, 1 };
  uint8_t prevEnable = enable;
  uint32_t prevGen = ArmIntent_Current(&intent);
  for (int i = 0; i < 6; i++) {
    tco = evaluate(errors[i], 0, 0, 0);
    apply(&tco);
    uint32_t gen = ArmIntent_Current(&intent);
    char msg[96];
    snprintf(msg, sizeof(msg), "transition %d: enable=%d (expected %d)", errors[i], enable, expectedEnable[i]);
    expect(enable == expectedEnable[i], msg);
    snprintf(msg, sizeof(msg), "transition %d: generation change=%d", errors[i], gen != prevGen ? 1 : 0);
    expect((gen != prevGen ? 1 : 0) == expectedGenChanges[i], msg);
    if (expectedEnable[i]) expect(PowerOutput_Armed(), "owner armed in the enabled range");
    else expect(!PowerOutput_Armed(), "owner not armed in the re-inhibited range");
    prevEnable = enable;
    prevGen = gen;
  }
  (void)prevEnable;

  printf(failures ? "transpotter_control: %d failure(s)\n" : "transpotter_control: all tests passed\n", failures);
  return failures ? 1 : 0;
}
