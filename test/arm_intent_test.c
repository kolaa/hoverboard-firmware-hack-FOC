/*
 * B2: logical ARM intent sources. Non-serial variants have no ARM command:
 * the rising edge of the final enable must be a valid intent source.
 */
#include <stdio.h>
#include "arm_intent.h"

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

int main(void) {
  ArmIntent a;
  ArmIntent_Init(&a);
  expect(ArmIntent_Current(&a) == 0, "no intent at start");

  expect(ArmIntent_OnEnable(&a, 0) == 0, "disabled stays at 0");
  expect(ArmIntent_OnEnable(&a, 1) == 1, "enable edge creates intent 1");
  expect(ArmIntent_OnEnable(&a, 1) == 1, "held enable is idempotent");
  expect(ArmIntent_OnEnable(&a, 0) == 1, "falling edge does not create an intent");
  expect(ArmIntent_OnEnable(&a, 1) == 2, "next enable edge creates intent 2");

  expect(ArmIntent_New(&a) == 3, "explicit event advances the intent");

  a.generation = 0xFFFFFFFEu;
  expect(ArmIntent_New(&a) == 0xFFFFFFFFu, "the last intent is reachable");
  expect(ArmIntent_Exhausted(&a) == 1, "exhaustion is reported");
  expect(ArmIntent_New(&a) == 0xFFFFFFFFu, "exhaustion does not wrap");
  expect(ArmIntent_OnEnable(&a, 1) == 0xFFFFFFFFu, "no new intent from the enable edge either");

  /* Non-serial profile: only the enable edge, never an ARM command. */
  ArmIntent_Init(&a);
  ArmIntent_OnEnable(&a, 1);
  expect(ArmIntent_Current(&a) != 0, "non-serial variant has a valid intent without an ARM command");

  printf(failures ? "arm_intent: %d failure(s)\n" : "arm_intent: all tests passed\n", failures);
  return failures ? 1 : 0;
}
