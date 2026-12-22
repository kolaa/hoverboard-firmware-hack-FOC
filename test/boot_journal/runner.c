/*
 * Host test runner for the boot journal model.
 *
 * Usage:
 *   runner Quick                       fast sampled profile
 *   runner Campaign                    exhaustive feasible subset
 *   runner Full                        Full: Campaign + exhaustive manifest
 *   runner Full <segment> <count>      run one manifest segment
 *   runner Full aggregate <count>      aggregate segment checkpoints
 *
 * INCOMPLETE is never reported as PASS.
 */
#include <stdio.h>
#include <string.h>

#include "test_util.h"

int test_flash_model_run(void);
int test_record_run(void);
int test_recovery_run(void);
int test_powercut_run(void);
int test_campaign_run(void);
int test_replay_main(int argc, char **argv);
int test_full_main(int argc, char **argv);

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
  } else if (strcmp(profile, "Replay") == 0) {
    return test_replay_main(argc - 2, argv + 2);
  } else {
    printf("profile '%s' is not implemented (Quick, Campaign, Full)\n", profile);
    return 2;
  }

  /* A segment or an aggregation is a manifest unit of work: do not re-run the
   * whole suite for every segment. */
  if (full && argc > 2) {
    return test_full_main(argc - 2, argv + 2);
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
    /* Exhaustive per-trace manifest; exits 3 while not fully covered. */
    return test_full_main(0, NULL);
  }
  printf("RESULT PASS\n");
  return 0;
}
