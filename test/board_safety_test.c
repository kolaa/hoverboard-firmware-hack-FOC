/*
 * B1: the output-inhibit latch. A latched diagnostic reason can never be
 * cleared, and no enable request (as a UART/debug command would make) can
 * lift it.
 */
#include <stdio.h>
#include "board_safety.h"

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
  board_safety_init();
  expect(board_safety_outputs_inhibited() == 1, "outputs inhibited after reset");
  expect(board_safety_allow_enable(1) == 0, "enable request rejected while inhibited");
  expect(board_safety_first_cause() == BOARD_DIAG_NONE, "no cause before any failure");

  expect(board_safety_authorize_startup() == 1, "clean startup may authorize outputs");
  expect(board_safety_outputs_inhibited() == 0, "outputs allowed after a clean startup");
  expect(board_safety_allow_enable(1) == 1, "enable request accepted after authorization");
  expect(board_safety_allow_enable(0) == 0, "a zero request is never turned into an enable");

  board_safety_latch(BOARD_DIAG_CONFIG_INVALID);
  expect(board_safety_outputs_inhibited() == 1, "a latched reason inhibits outputs again");
  expect(board_safety_first_cause() == BOARD_DIAG_CONFIG_INVALID, "first cause recorded");

  /* Any later attempt, including a command-like re-authorization, fails. */
  expect(board_safety_authorize_startup() == 0, "latched startup cannot be re-authorized");
  expect(board_safety_allow_enable(1) == 0, "ARM-like request cannot lift the latch");
  expect(board_safety_outputs_inhibited() == 1, "still inhibited after the request");

  board_safety_latch(BOARD_DIAG_CLOCK_INIT);
  expect(board_safety_first_cause() == BOARD_DIAG_CONFIG_INVALID, "first cause is kept, not overwritten");
  expect(board_safety_outputs_inhibited() == 1, "later reason keeps the latch");

  /* The fail contract is terminal for every reason: no output, no re-auth. */
  int terminal = 1;
  for (int r = BOARD_DIAG_CLOCK_INIT; r <= BOARD_DIAG_OUTPUT_INHIBIT; r++) {
    board_safety_init();
    board_safety_latch((board_diag_reason_t)r);
    if (board_safety_allow_enable(1) != 0) terminal = 0;
    if (board_safety_authorize_startup() != 0) terminal = 0;
    if (board_safety_outputs_inhibited() != 1) terminal = 0;
  }
  expect(terminal, "every diagnostic reason is terminal for outputs");

  printf("diag names: %s %s %s\n", board_diag_name(BOARD_DIAG_CONFIG_INVALID),
         board_diag_name(BOARD_DIAG_CLOCK_INIT), board_diag_name(BOARD_DIAG_OUTPUT_INHIBIT));

  printf(failures ? "board_safety: %d failure(s)\n" : "board_safety: all tests passed\n", failures);
  return failures ? 1 : 0;
}
