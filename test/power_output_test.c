/*
 * B2 / M02-M06: portable MOE owner state machine.
 */
#include <stdio.h>
#include <string.h>
#include "power_output.h"
#include "arm_session.h"

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static uint32_t armSeq;
static uint32_t arm_request(power_output_t *p) {
  power_output_set_arm_generation(p, ++armSeq);
  return power_output_request(p);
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
  (void)arm_request(&p);
  expect(power_output_step(&p, &in, p.generation, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M02: a request during calibration is inhibited");
  expect(power_output_state(&p) == POWER_OUTPUT_IDLE, "M02: calibration revokes the request");

  /* M03: first enable only after preparation and both timer boundaries. */
  power_output_init(&p);
  in = valid_inputs();
  uint32_t gen = arm_request(&p);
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
  gen = arm_request(&p);
  (void)power_output_step(&p, &in, gen, 1, 0);
  power_output_revoke(&p);
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M04: stale generation after revoke is rejected");
  uint32_t gen2 = arm_request(&p);
  expect(gen2 != gen, "M04: a new request has a new generation");
  expect(power_output_step(&p, &in, gen2, 0, 1) == POWER_OUTPUT_PREPARE, "M04: new request prepares");
  power_output_revoke(&p);   /* simulated pending IRQ wins the boundary */
  expect(power_output_step(&p, &in, gen2, 1, 1) == POWER_OUTPUT_INHIBIT,
         "M04: old decision cannot return MOE after revoke");
  expect(!power_output_is_armed(&p), "M04: never armed");

  /* M05: current chopping is immediate; re-enable needs a repeated recheck. */
  power_output_init(&p);
  gen = arm_request(&p);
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
  gen = arm_request(&p);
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
  gen = arm_request(&p);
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
    gen = arm_request(&p);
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

  /* Transpotter: analog control has no neutral, a fresh frame is equivalent. */
  power_output_init(&p);
  in = valid_inputs();
  in.neutralFresh = 1;
  gen = arm_request(&p);
  (void)power_output_step(&p, &in, gen, 1, 1);
  (void)power_output_step(&p, &in, gen, 1, 1);
  power_output_mark_armed(&p, gen);
  expect(power_output_is_armed(&p), "Transpotter can reach ARMED after a valid request");

  /* ARM lifecycle: the request is bound to one logical ARM intent. */
  power_output_init(&p);
  in = valid_inputs();
  power_output_set_arm_generation(&p, 5);
  gen = power_output_request(&p);
  expect(gen != 0, "intent 5 request accepted");
  power_output_revoke(&p);
  power_output_set_arm_generation(&p, 5);   /* same intent again: no-op */
  expect(power_output_request(&p) == 0, "the same ARM intent cannot be re-requested after revoke");
  expect(power_output_step(&p, &in, gen, 1, 1) == POWER_OUTPUT_INHIBIT, "revoked intent decision rejected");

  power_output_set_arm_generation(&p, 6);
  uint32_t gen6 = power_output_request(&p);
  expect(gen6 != 0 && gen6 != gen, "a new ARM intent gets a new permission");

  /* A new intent supersedes a pending request. */
  power_output_set_arm_generation(&p, 7);
  expect(power_output_state(&p) == POWER_OUTPUT_IDLE, "new intent revokes the pending request");
  expect(power_output_step(&p, &in, gen6, 1, 1) == POWER_OUTPUT_INHIBIT, "superseded decision rejected");

  /* Generation exhaustion is refused, never wrapped. */
  power_output_init(&p);
  power_output_set_arm_generation(&p, 8);
  p.generation = 0xFFFFFFFFu;
  expect(power_output_request(&p) == 0, "exhausted generation space refused");
  expect(p.exhausted == 1, "exhaustion is recorded");

  /* Intent exhaustion is a permanent refusal, not a wrap. */
  power_output_init(&p);
  power_output_set_arm_generation(&p, 0xFFFFFFFFu);
  uint32_t lastGen = power_output_request(&p);
  expect(lastGen != 0, "the last intent can be requested once");
  power_output_revoke(&p);
  power_output_set_arm_generation(&p, 0xFFFFFFFFu);
  expect(power_output_request(&p) == 0, "after exhaustion every new intent is refused");

  /* Cause priority: a hardware fault is not overwritten by a later chop. */
  power_output_init(&p);
  power_output_set_arm_generation(&p, 40);
  (void)power_output_request(&p);
  power_output_note_unexpected(&p, POWER_OFF_CAUSE_HARDWARE_FAULT);
  power_output_note_current_limit(&p);
  expect(power_output_off_cause(&p) == POWER_OFF_CAUSE_HARDWARE_FAULT,
         "a current limit does not mask a hardware fault");

  /* B2-12: deadline with reserve. */
  expect(power_output_deadline_ok(1000, 4000, 200) == 1, "deadline with margin accepted");
  expect(power_output_deadline_ok(3800, 4000, 200) == 1, "exact margin boundary accepted");
  expect(power_output_deadline_ok(3801, 4000, 200) == 0, "over the reserved margin rejected");
  expect(power_output_deadline_ok(0, 200, 200) == 0, "zero margin rejected");

  /* B2-01: the reported ARM state waits for the owner. */
  expect(power_output_arm_status(1, 1, 0) == ARM_STATE_WAIT_NEUTRAL, "ARM status waits while preparing");
  expect(power_output_arm_status(1, 1, 1) == ARM_STATE_ARMED, "ARM status armed after confirmation");
  expect(power_output_arm_status(0, 0, 0) == ARM_STATE_DISARMED, "ARM status disarmed without a request");

  printf(failures ? "power_output: %d failure(s)\n" : "power_output: all tests passed\n", failures);
  return failures ? 1 : 0;
}
