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
  bool full = false;
  if (strcmp(profile, "Quick") == 0) {
    g_exhaustive = false;
  } else if (strcmp(profile, "Campaign") == 0) {
    g_exhaustive = true;
  } else if (strcmp(profile, "Full") == 0) {
    g_exhaustive = true;
    full = true;
  } else {
    printf("profile '%s' is not implemented yet (Quick, Campaign, Full)\n", profile);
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
  if (full) {
    /* INCOMPLETE is not PASS: the plan's Full also enumerates every reachable
     * program16 outcome of the reference traces (estimated 4,279,928). */
    printf("FULL MANIFEST: INCOMPLETE - exhaustive program16 mask enumeration is not implemented\n");
    return 3;
  }
  printf("RESULT PASS\n");
  return 0;
}
