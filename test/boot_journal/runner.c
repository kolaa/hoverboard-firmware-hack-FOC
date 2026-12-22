/*
 * Host test runner for the boot journal model.
 *
 * Usage: runner.exe [Quick]
 * Quick runs every deterministic host test. Full and Replay arrive with the
 * power-cut campaign (T6); asking for them now is an explicit error instead
 * of a silent pass.
 */
#include <stdio.h>
#include <string.h>

#include "test_util.h"

int test_flash_model_run(void);
int test_record_run(void);
int test_recovery_run(void);
int test_powercut_run(void);
int test_campaign_run(void);

int test_failures = 0;
bool g_exhaustive = false;

int main(int argc, char **argv) {
  const char *profile = (argc > 1) ? argv[1] : "Quick";
  if (strcmp(profile, "Quick") == 0) {
    g_exhaustive = false;
  } else if (strcmp(profile, "Campaign") == 0) {
    g_exhaustive = true;
  } else {
    printf("profile '%s' is not implemented yet (Quick, Campaign)\n", profile);
    return 2;
  }

  int failed = 0;
  int n = test_flash_model_run();
  printf("flash_model: %s (%d failure(s))\n", n == 0 ? "PASS" : "FAIL", n);
  failed += n;
  n = test_record_run();
  printf("record: %s (%d failure(s))\n", n == 0 ? "PASS" : "FAIL", n);
  failed += n;
  n = test_recovery_run();
  printf("recovery: %s (%d failure(s))\n", n == 0 ? "PASS" : "FAIL", n);
  failed += n;
  n = test_powercut_run();
  printf("powercut: %s (%d failure(s))\n", n == 0 ? "PASS" : "FAIL", n);
  failed += n;
  n = test_campaign_run();
  printf("campaign: %s (%d failure(s))\n", n == 0 ? "PASS" : "FAIL", n);
  failed += n;

  if (failed != 0) {
    printf("RESULT FAIL (%d)\n", failed);
    return 1;
  }
  printf("RESULT PASS\n");
  return 0;
}
