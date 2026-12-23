/*
 * B1: a diagnostic image must stay inhibited after a healthy start, a
 * received ARM and repeated authorization attempts.
 */
#include <stdio.h>
#include "board_safety.h"

#if !BOARD_DIAGNOSTIC_IMAGE
#error "this test must be built with -DBOARD_DIAGNOSTIC_IMAGE=1"
#endif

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
  expect(board_safety_image_is_diagnostic() == 1, "diagnostic image marker is set");
  expect(board_safety_first_cause() == BOARD_DIAG_NONE, "healthy configuration: no cause");

  /* A valid ARM request arrives and authorization is retried. */
  for (int i = 0; i < 5; i++) {
    expect(board_safety_allow_enable(1) == 0, "ARM request cannot enable a diagnostic image");
    expect(board_safety_authorize_startup() == 0, "authorization never clears the diagnostic image");
  }
  expect(board_safety_outputs_inhibited() == 1, "outputs stay inhibited");
  expect(board_safety_first_cause() == BOARD_DIAG_NONE, "no failure was needed to stay inhibited");

  /* Even another latch does not change the outcome. */
  board_safety_latch(BOARD_DIAG_DMA_ERROR);
  expect(board_safety_allow_enable(1) == 0, "still refused after a latch");
  expect(board_safety_first_cause() == BOARD_DIAG_DMA_ERROR, "cause recorded");

  printf(failures ? "board_safety_diag: %d failure(s)\n" : "board_safety_diag: all tests passed\n", failures);
  return failures ? 1 : 0;
}
