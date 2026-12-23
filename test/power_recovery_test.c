/*
 * Host test for the supply-recovery debounce policy. After a power dip the
 * board may leave a transient safe-inhibit state only after the supply has
 * stayed stable continuously for the whole hold interval.
 */
#include <stdio.h>
#include "power_recovery.h"

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

int main(void) {
  power_recovery_t r;
  power_recovery_init(&r);

  expect(power_recovery_update(&r, 0, 0u, 100u) == 0,
         "unstable supply never recovers");
  expect(power_recovery_update(&r, 1, 1000u, 100u) == 0,
         "first stable sample starts the timer");
  expect(power_recovery_update(&r, 1, 1099u, 100u) == 0,
         "short stable window does not recover");
  expect(power_recovery_update(&r, 1, 1100u, 100u) != 0,
         "stable window reaching hold recovers");

  power_recovery_init(&r);
  expect(power_recovery_update(&r, 1, 2000u, 500u) == 0, "timer armed");
  expect(power_recovery_update(&r, 1, 2400u, 500u) == 0, "still short");
  expect(power_recovery_update(&r, 0, 2450u, 500u) == 0, "dip clears timer");
  expect(power_recovery_update(&r, 1, 2500u, 500u) == 0, "restart after dip");
  expect(power_recovery_update(&r, 1, 2999u, 500u) == 0, "restarted timer short");
  expect(power_recovery_update(&r, 1, 3000u, 500u) != 0, "restarted timer recovers");

  /* HAL_GetTick wraps at 32 bits; unsigned elapsed must still work. */
  power_recovery_init(&r);
  expect(power_recovery_update(&r, 1, 0xFFFFFFC0u, 100u) == 0, "wrap timer armed");
  expect(power_recovery_update(&r, 1, 0x00000023u, 100u) == 0, "wrap 99 ms elapsed");
  expect(power_recovery_update(&r, 1, 0x00000024u, 100u) != 0, "wrap 100 ms elapsed");

  printf(failures ? "power_recovery: %d failure(s)\n"
                  : "power_recovery: all tests passed\n", failures);
  return failures ? 1 : 0;
}
