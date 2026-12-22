/*
 * B2-07: behavioural Transpotter test, compiled with -DVARIANT_TRANSPOTTER.
 * The enable/re-inhibit decision is the real extracted function; the owner is
 * the real power_output state machine.
 */
#include <stdio.h>
#include <string.h>
#include "power_output.h"
#include "transpotter_control.h"

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

static power_output_t po;
static uint32_t intent;

static power_output_inputs_t owner_inputs(const TranspotterControlOutput *tco) {
  power_output_inputs_t in;
  memset(&in, 0, sizeof(in));
  in.armValid = tco->enable;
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

/* One main-loop publication followed by two FOC passes. */
static void publish_and_step(const TranspotterControlOutput *tco, int newIntent) {
  if (newIntent) intent++;
  power_output_set_arm_generation(&po, intent);
  if (tco->enable) (void)power_output_request(&po);
  else power_output_revoke(&po);

  power_output_inputs_t in = owner_inputs(tco);
  (void)power_output_step(&po, &in, po.generation, 1, 1);
  (void)power_output_step(&po, &in, po.generation, 1, 1);
  power_output_mark_armed(&po, po.generation);
}

static TranspotterControlOutput evaluate(int32_t err, int timeout, int button, int latch) {
  TranspotterControlInput in = { err, (uint8_t)timeout, (uint8_t)button, (uint8_t)latch };
  TranspotterControlOutput out;
  Transpotter_Evaluate(&in, &out);
  return out;
}

int main(void) {
  power_output_init(&po);
  intent = 0;

  /* Positive distance request. */
  TranspotterControlOutput tco = evaluate(100, 0, 0, 0);
  expect(tco.enable == 1 && tco.applyMotion == 1 && tco.neutralEquivalent == 1, "distance request is active");
  publish_and_step(&tco, 1);
  expect(power_output_is_armed(&po), "TranspotterCanReachArmedAfterValidDistanceRequest");

  /* Button re-inhibits. */
  tco = evaluate(100, 0, 1, 0);
  expect(tco.enable == 0 && tco.applyMotion == 0, "button inhibits");
  publish_and_step(&tco, 1);
  expect(!power_output_is_armed(&po), "button drops the ARM");

  /* Input loss: no enable and no neutral equivalent. */
  tco = evaluate(100, 1, 0, 0);
  expect(tco.enable == 0 && tco.neutralEquivalent == 0, "input loss inhibits and is not neutral");

  /* Re-inhibit when too far, then a new request can arm again. */
  tco = evaluate(-400, 0, 0, 0);
  expect(tco.enable == 0 && tco.applyMotion == 0, "far target re-inhibits");
  publish_and_step(&tco, 1);
  expect(!power_output_is_armed(&po), "re-inhibit keeps the bridges off");
  tco = evaluate(100, 0, 0, 0);
  publish_and_step(&tco, 1);
  expect(power_output_is_armed(&po), "a new valid distance request re-arms");

  /* Mid range: motion is still applied but the enable is not requested. */
  tco = evaluate(-100, 0, 0, 0);
  expect(tco.enable == 0 && tco.applyMotion == 1, "mid range applies motion without enable");

  printf(failures ? "transpotter_control: %d failure(s)\n" : "transpotter_control: all tests passed\n", failures);
  return failures ? 1 : 0;
}
