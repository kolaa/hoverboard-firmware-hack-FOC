/*
 * B2 / M02-M06: portable MOE owner state machine.
 */
#include <stdio.h>
#include <string.h>
#include "power_output.h"

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static power_output_inputs_t valid_inputs(void) {
  power_output_inputs_t in;
  memset(&in, 0, sizeof(in));
  in.armValid = 1;
  in.neutralFresh = 1;
  in.inputsValid = 1;
  in.noFault = 1;
  in.powerOk = 1;
  in.adcFresh = 1;
  in.calibrationDone = 1;
  in.deadlineOk = 1;
  in.leftCurrent = 10;
  in.rightCurrent = 10;
  in.currentLimit = 100;
  return in;
}

int main(void) {
  power_output_t p;
  power_output_inputs_t in = valid_inputs();

  /* M02: no request, no enable, even with every condition true. */
  power_output_init(&p);
  expect(power_output_step(&p, &in, p.generation, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M02: valid inputs without a request never enable");

  /* M02: 1999/2000/2001 calibration frames with a silent UART still never
   * enable; a request during calibration is revoked. */
  int frames[] = { 1999, 2000, 2001 };
  for (int i = 0; i < 3; i++) {
    power_output_init(&p);
    in = valid_inputs();
    in.calibrationDone = (frames[i] >= 2000);
    char msg[80];
    snprintf(msg, sizeof(msg), "M02: %d frames do not enable", frames[i]);
    expect(power_output_step(&p, &in, p.generation, 1, 1) == POWER_OUTPUT_INHIBIT, msg);
  }
  power_output_init(&p);
  in = valid_inputs();
  in.calibrationDone = 0;
  (void)power_output_request(&p);
  expect(power_output_step(&p, &in, p.generation, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M02: a request during calibration is inhibited");
  expect(power_output_state(&p) == POWER_OUTPUT_IDLE, "M02: calibration revokes the request");

  /* M03: first enable only after preparation and both timer boundaries. */
  power_output_init(&p);
  in = valid_inputs();
  uint32_t gen = power_output_request(&p);
  expect(power_output_step(&p, &in, gen, 1, 0) == POWER_OUTPUT_PREPARE, "M03: one boundary is not enough");
  power_output_mark_armed(&p, gen);
  expect(!power_output_is_armed(&p), "M03: no premature ARMED");
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_CONFIRM, "M03: both boundaries -> confirm");
  power_output_mark_armed(&p, gen);
  expect(power_output_is_armed(&p), "M03: ARMED after confirmation");
  expect(p.enables == 1, "M03: exactly one enable");
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_HOLD, "M03: armed keeps MOE");

  /* M04: a revoke between stages invalidates the old generation, including a
   * request masked by a pending IRQ. */
  power_output_init(&p);
  gen = power_output_request(&p);
  (void)power_output_step(&p, &in, gen, 1, 0);
  power_output_revoke(&p);
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M04: stale generation after revoke is rejected");
  uint32_t gen2 = power_output_request(&p);
  expect(gen2 != gen, "M04: a new request has a new generation");
  expect(power_output_step(&p, &in, gen2, 0, 1) == POWER_OUTPUT_PREPARE, "M04: new request prepares");
  power_output_revoke(&p);   /* simulated pending IRQ wins the boundary */
  expect(power_output_step(&p, &in, gen2, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M04: old decision cannot return MOE after revoke");
  expect(!power_output_is_armed(&p), "M04: never armed");

  /* M05: current chopping is immediate; re-enable needs a repeated recheck. */
  power_output_init(&p);
  gen = power_output_request(&p);
  (void)power_output_step(&p, &in, gen, 1, 1);   /* write safe CCRs */
  (void)power_output_step(&p, &in, gen, 1, 1);   /* both boundaries seen */
  power_output_mark_armed(&p, gen);
  uint32_t enablesBefore = p.enables;
  in.leftCurrent = 500;
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT, "M05: overcurrent inhibits immediately");
  in.leftCurrent = 10;
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT, "M05: first good frame still inhibited");
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_HOLD, "M05: second good frame re-enables");
  expect(p.enables == enablesBefore, "M05: chopping does not create a new ARM");
  in.rightCurrent = 500;
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT, "M05: right current inhibits too");
  in.rightCurrent = 10;
  in.noFault = 0;   /* one motor error code */
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT, "M05: motor error inhibits both");
  expect(power_output_state(&p) == POWER_OUTPUT_IDLE, "M05: motor error revokes the request");
  in = valid_inputs();
  in.armValid = 0;  /* DISARM */
  expect(power_output_step(&p, &in, p.generation, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M05: no exit from chopping after DISARM");

  /* Critical regression: a non-neutral command after ARMED must not revoke.
   * Neutral is only a request precondition. */
  power_output_init(&p);
  in = valid_inputs();
  gen = power_output_request(&p);
  (void)power_output_step(&p, &in, gen, 1, 1);
  (void)power_output_step(&p, &in, gen, 1, 1);
  power_output_mark_armed(&p, gen);
  uint32_t armedGen = p.generation;
  in.neutralFresh = 0;                 /* motion commanded: neutral drops */
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_HOLD,
         "neutral loss after ARMED does not revoke");
  expect(power_output_is_armed(&p) && p.generation == armedGen, "still the same ARM");

  /* Neutral missing before confirmation: never arms, but is not a hard fault. */
  power_output_init(&p);
  in = valid_inputs();
  gen = power_output_request(&p);
  in.neutralFresh = 0;
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_PREPARE, "no neutral: preparing only");
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_PREPARE, "no neutral: no confirm");
  power_output_mark_armed(&p, gen);
  expect(!power_output_is_armed(&p), "no neutral: never armed");

  /* MOE readback decision. */
  expect(power_output_moe_readback_ok(1, 1, 1), "readback on: both set");
  expect(!power_output_moe_readback_ok(1, 1, 0), "readback on: one missing rejected");
  expect(power_output_moe_readback_ok(0, 0, 0), "readback off: both clear");
  expect(!power_output_moe_readback_ok(0, 0, 1), "readback off: one set rejected");

  /* M06: every other safety input revokes independently. */
  const char *names[] = { "arm", "inputs", "fault", "power", "adc", "calibration", "deadline" };
  for (int i = 0; i < 7; i++) {
    power_output_init(&p);
    in = valid_inputs();
    gen = power_output_request(&p);
    (void)power_output_step(&p, &in, gen, 1, 1);
    (void)power_output_step(&p, &in, gen, 1, 1);
    power_output_mark_armed(&p, gen);
    in = valid_inputs();
    switch (i) {
      case 0: in.armValid = 0; break;
      case 1: in.inputsValid = 0; break;
      case 2: in.noFault = 0; break;
      case 3: in.powerOk = 0; break;
      case 4: in.adcFresh = 0; break;
      case 5: in.calibrationDone = 0; break;
      case 6: in.deadlineOk = 0; break;
    }
    char msg[96];
    snprintf(msg, sizeof(msg), "M06: %s failure inhibits and revokes", names[i]);
    expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT, msg);
    expect(power_output_state(&p) == POWER_OUTPUT_IDLE, "M06: state returns to IDLE");
  }

  printf(failures ? "power_output: %d failure(s)\n" : "power_output: all tests passed\n", failures);
  return failures ? 1 : 0;
}
