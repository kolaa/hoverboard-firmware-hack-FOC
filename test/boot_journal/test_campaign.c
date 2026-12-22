/*
 * T6: deterministic campaign, uniqueness history and counterexample capture.
 *
 * The campaign is seeded and reproducible. Every power-cut injection is chosen
 * from the real allocate_once trace, is a reachable mask, and is verified to
 * have actually fired. A planned-but-not-fired injection is a coverage error.
 *
 * Three campaigns:
 *   A recoverable single faults (a cut, then a clean recovery)
 *   B double faults (a second cut on the recovery trace)
 *   C irreversible damage (persistent bit corruption)
 */
#include <stdio.h>
#include <string.h>

#if defined(_WIN32)
#include <direct.h>
#define CAMPAIGN_MKDIR(p) _mkdir(p)
#else
#include <sys/stat.h>
#define CAMPAIGN_MKDIR(p) mkdir(p, 0755)
#endif

#include "boot_journal.h"
#include "fixtures.h"
#include "flash_model.h"
#include "oracle.h"
#include "test_util.h"

#define ARTIFACT_DIR "test/boot_journal/build/t6-counterexample"
#define MAX_HISTORY 256

static flash_t g_flash;
static flash_image_t g_image;

typedef struct {
  int page;
  int offset;
  uint16_t value;
} prog_op_t;

typedef struct {
  uint32_t values[MAX_HISTORY];
  int count;
  uint32_t last;
  uint32_t last_generation;
  bool reached64;
} history_t;

static uint32_t prng(uint32_t *state) {
  *state = *state * 1664525u + 1013904223u;
  return *state;
}

static void load_image(const flash_image_t *image) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, image);
  flash_reset_journal(&g_flash);
}

static void new_context(boot_journal_t *j, bool provisioned) {
  boot_storage_t storage = fixture_storage(&g_flash);
  boot_journal_init(j, &storage, &FIXTURE_BINDING, provisioned);
}

static int capture_program_ops(prog_op_t *ops, int capacity) {
  int n = 0;
  for (size_t i = 0; i < g_flash.journal_len && n < capacity; i++) {
    flash_op_t op;
    int page;
    int offset;
    uint16_t value;
    flash_result_t result;
    if (!flash_journal_op_at(&g_flash, i, &op, &page, &offset, &value, &result)) {
      break;
    }
    if (op == FLASH_OP_PROGRAM16) {
      ops[n++] = (prog_op_t){page, offset, value};
    }
  }
  return n;
}

static bool injection_fired(int page, int offset, uint16_t observed) {
  for (size_t i = 0; i < g_flash.journal_len; i++) {
    flash_op_t op;
    int p;
    int o;
    uint16_t value;
    flash_result_t result;
    if (!flash_journal_op_at(&g_flash, i, &op, &p, &o, &value, &result)) {
      break;
    }
    if (op == FLASH_OP_PROGRAM16 && p == page && o == offset && value == observed &&
        result == FLASH_ERR_IO) {
      return true;
    }
  }
  return false;
}

/* A reachable interruption of a halfword: observed must keep every 1 bit of
 * the target and may clear any subset of the rest. */
static uint16_t reachable_mask(uint16_t target, uint32_t random) {
  uint16_t mask = (uint16_t)random & (uint16_t)~target;
  if (mask == 0) {
    mask = (uint16_t)~target; /* always make progress when possible */
  }
  return (uint16_t)(target | mask);
}

static bool history_record(history_t *h, const boot_alloc_t *r, unsigned *transfers) {
  if (!r->valid) {
    return false;
  }
  bool ok = r->counter > h->last;
  for (int i = 0; i < h->count; i++) {
    if (h->values[i] == r->counter) {
      ok = false;
    }
  }
  CHECK(ok);
  if (r->generation > h->last_generation) {
    (*transfers)++;
  }
  if (r->counter >= 64u) {
    h->reached64 = true;
  }
  if (h->count < MAX_HISTORY) {
    h->values[h->count++] = r->counter;
  }
  h->last = r->counter;
  h->last_generation = r->generation;
  return ok;
}

/* ---- counterexample capture ---- */

typedef struct {
  int seed;
  int step;
  const char *action;
  uint32_t expected;
  uint32_t actual;
} counterexample_t;

static bool write_bytes(const char *path, const void *data, size_t length) {
  FILE *f = fopen(path, "wb");
  if (f == NULL) {
    return false;
  }
  bool ok = fwrite(data, 1, length, f) == length;
  fclose(f);
  return ok;
}

static bool write_text(const char *path, const char *text) { return write_bytes(path, text, strlen(text)); }

static bool capture_counterexample(const char *dir, const counterexample_t *ce, const flash_image_t *input,
                                   const flash_image_t *interrupted, const flash_image_t *recovered,
                                   const char *trace) {
  char path[256];
  bool ok = true;
  snprintf(path, sizeof(path), "%s/input.bin", dir);
  ok = write_bytes(path, input, sizeof(*input)) && ok;
  snprintf(path, sizeof(path), "%s/interrupted.bin", dir);
  ok = write_bytes(path, interrupted, sizeof(*interrupted)) && ok;
  snprintf(path, sizeof(path), "%s/recovered.bin", dir);
  ok = write_bytes(path, recovered, sizeof(*recovered)) && ok;
  snprintf(path, sizeof(path), "%s/trace.jsonl", dir);
  ok = write_text(path, trace) && ok;
  char json[256];
  snprintf(json, sizeof(json), "{\"seed\":%d,\"step\":%d,\"action\":\"%s\",\"expected\":%u,\"actual\":%u}\n",
           ce->seed, ce->step, ce->action, ce->expected, ce->actual);
  snprintf(path, sizeof(path), "%s/expected.json", dir);
  ok = write_text(path, json) && ok;
  return ok;
}

static bool campaign_capture(int seed, int step, const char *action, uint32_t expected, uint32_t actual,
                             const flash_image_t *input, const flash_image_t *interrupted,
                             const flash_image_t *recovered, const char *trace) {
  CAMPAIGN_MKDIR("test/boot_journal/build");
  CAMPAIGN_MKDIR(ARTIFACT_DIR);
  counterexample_t ce = {seed, step, action, expected, actual};
  return capture_counterexample(ARTIFACT_DIR, &ce, input, interrupted, recovered, trace);
}

/* ---- campaign A: recoverable single faults ---- */

static unsigned g_planned_injections;
static unsigned g_fired_injections;
static unsigned g_completed_series;
static unsigned g_transfers;
static unsigned g_recoveries;
static unsigned g_reached64;

static int g_replay_seed = -1;
static int g_replay_step = -1;
static uint32_t g_replay_value;
static bool g_replay_found;

static bool run_recoverable_step(uint32_t *rng, flash_image_t *image, history_t *hist) {
  load_image(image);
  boot_journal_t scan_ctx;
  new_context(&scan_ctx, true);
  boot_inspect_t scan;
  boot_journal_inspect(&scan_ctx, &scan);
  if (scan.status != BOOT_STATUS_OK) {
    return false;
  }

  if (scan.plan == BOOT_PLAN_APPEND) {
    /* Clean trace of the real write. */
    load_image(image);
    boot_journal_t trace_ctx;
    new_context(&trace_ctx, true);
    boot_alloc_t clean;
    boot_journal_allocate_once(&trace_ctx, &clean);
    if (!clean.valid) {
      return false;
    }
    prog_op_t ops[64];
    int n = capture_program_ops(ops, 64);
    if (n == 0) {
      return false;
    }

    int k = (int)(prng(rng) % (uint32_t)n);
    uint16_t observed = reachable_mask(ops[k].value, prng(rng));

    load_image(image);
    flash_inject_program_result(&g_flash, ops[k].page, ops[k].offset, observed);
    boot_journal_t run_ctx;
    new_context(&run_ctx, true);
    boot_alloc_t out;
    boot_journal_allocate_once(&run_ctx, &out);
    g_planned_injections++;
    if (!injection_fired(ops[k].page, ops[k].offset, observed)) {
      printf("COVERAGE ERROR: planned injection did not fire (page %d offset %d)\n", ops[k].page,
             ops[k].offset);
      CHECK(false);
      return false;
    }
    g_fired_injections++;
    flash_save_image(&g_flash, image);
    if (out.valid) {
      history_record(hist, &out, &g_transfers);
    } else {
      boot_journal_t rec_ctx;
      new_context(&rec_ctx, true);
      boot_alloc_t rec;
      boot_journal_allocate_once(&rec_ctx, &rec);
      flash_save_image(&g_flash, image);
      if (!rec.valid) {
        CHECK(false); /* a single cut in an append must be recoverable */
        return false;
      }
      g_recoveries++;
      history_record(hist, &rec, &g_transfers);
    }
  } else {
    /* Transfer: run it normally and record the published number. */
    boot_journal_t run_ctx;
    new_context(&run_ctx, true);
    boot_alloc_t out;
    boot_journal_allocate_once(&run_ctx, &out);
    flash_save_image(&g_flash, image);
    if (!out.valid) {
      return false;
    }
    history_record(hist, &out, &g_transfers);
  }
  return true;
}

static void campaign_recoverable(int seeds, int steps) {
  int first_seed = (g_replay_seed > 0) ? g_replay_seed : 1;
  for (int seed = first_seed; seed <= seeds; seed++) {
    fixture_clear(&g_image);
    fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
    history_t hist;
    memset(&hist, 0, sizeof(hist));
    hist.last_generation = 1;
    uint32_t rng = (uint32_t)seed * 2654435761u + 1u;
    bool completed = true;
    for (int step = 0; step < steps; step++) {
      if (!run_recoverable_step(&rng, &g_image, &hist)) {
        completed = false;
        break;
      }
      if (seed == g_replay_seed && step == g_replay_step) {
        g_replay_value = hist.last;
        g_replay_found = true;
        return;
      }
    }
    if (completed) {
      g_completed_series++;
      if (hist.reached64) {
        g_reached64++;
      }
    }
  }
}

/* ---- campaign B: double faults ---- */

static unsigned g_planned_double;
static unsigned g_fired_double;
static unsigned g_second_fired;

static void campaign_double_faults(int seeds, int steps) {
  for (int seed = 1; seed <= seeds; seed++) {
    fixture_clear(&g_image);
    fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
    history_t hist;
    memset(&hist, 0, sizeof(hist));
    hist.last_generation = 1;
    uint32_t rng = (uint32_t)seed * 2246822519u + 7u;
    for (int step = 0; step < steps; step++) {
      load_image(&g_image);
      boot_journal_t scan_ctx;
      new_context(&scan_ctx, true);
      boot_inspect_t scan;
      boot_journal_inspect(&scan_ctx, &scan);
      if (scan.status != BOOT_STATUS_OK || scan.plan != BOOT_PLAN_APPEND) {
        break;
      }

      /* First fault on the real trace. */
      load_image(&g_image);
      boot_journal_t trace_ctx;
      new_context(&trace_ctx, true);
      boot_alloc_t clean;
      boot_journal_allocate_once(&trace_ctx, &clean);
      prog_op_t ops[64];
      int n = capture_program_ops(ops, 64);
      if (n == 0) {
        break;
      }
      int k1 = (int)(prng(&rng) % (uint32_t)n);
      uint16_t observed1 = reachable_mask(ops[k1].value, prng(&rng));
      load_image(&g_image);
      flash_inject_program_result(&g_flash, ops[k1].page, ops[k1].offset, observed1);
      boot_journal_t run_ctx;
      new_context(&run_ctx, true);
      boot_alloc_t out;
      boot_journal_allocate_once(&run_ctx, &out);
      g_planned_double++;
      if (!injection_fired(ops[k1].page, ops[k1].offset, observed1)) {
        printf("COVERAGE ERROR: first double-fault injection did not fire\n");
        CHECK(false);
        break;
      }
      g_fired_double++;
      flash_save_image(&g_flash, &g_image);
      if (out.valid) {
        history_record(&hist, &out, &g_transfers);
        continue;
      }

      /* Second fault on the recovery trace. */
      load_image(&g_image);
      boot_journal_t rec_trace_ctx;
      new_context(&rec_trace_ctx, true);
      boot_alloc_t rec_clean;
      boot_journal_allocate_once(&rec_trace_ctx, &rec_clean);
      prog_op_t ops2[64];
      int n2 = capture_program_ops(ops2, 64);
      if (n2 == 0) {
        break;
      }
      int k2 = (int)(prng(&rng) % (uint32_t)n2);
      uint16_t observed2 = reachable_mask(ops2[k2].value, prng(&rng));

      load_image(&g_image);
      flash_inject_program_result(&g_flash, ops2[k2].page, ops2[k2].offset, observed2);
      boot_journal_t rec_ctx;
      new_context(&rec_ctx, true);
      boot_alloc_t rec;
      boot_journal_allocate_once(&rec_ctx, &rec);
      g_planned_double++;
      if (!injection_fired(ops2[k2].page, ops2[k2].offset, observed2)) {
        printf("COVERAGE ERROR: second double-fault injection did not fire\n");
        CHECK(false);
        break;
      }
      g_fired_double++;
      g_second_fired++;
      flash_save_image(&g_flash, &g_image);
      if (rec.valid) {
        history_record(&hist, &rec, &g_transfers);
      } else {
        break; /* irreversible after two faults: restart next seed */
      }
    }
  }
}

/* ---- campaign C: irreversible damage ---- */

static void campaign_damage(int cases) {
  int locked = 0;
  int issued = 0;
  for (int c = 0; c < cases; c++) {
    fixture_clear(&g_image);
    fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
    fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
    uint32_t rng = (uint32_t)c * 747796405u + 11u;
    int page = (int)(prng(&rng) % BOOT_PAGE_COUNT);
    int offset = (int)(prng(&rng) % BOOT_PAGE_SIZE);
    g_image.pages[page][offset] ^= (uint8_t)(1u << (prng(&rng) % 8u));
    load_image(&g_image);
    boot_journal_t j;
    new_context(&j, true);
    boot_alloc_t out;
    boot_journal_allocate_once(&j, &out);
    if (out.valid) {
      CHECK(out.counter >= 2u); /* id 1 is never re-issued */
      issued++;
    } else {
      CHECK(!out.valid);
      CHECK_EQ(out.counter, 0u);
      locked++;
    }
  }
  CHECK_EQ(locked + issued, cases);
  CHECK(locked > 0);
}

/* ---- replay ---- */

static int replay_file(const char *path) {
  FILE *f = fopen(path, "rb");
  if (f == NULL) {
    printf("cannot open %s\n", path);
    return 2;
  }
  char text[512] = {0};
  size_t n = fread(text, 1, sizeof(text) - 1, f);
  fclose(f);
  text[n] = 0;

  int seed = -1;
  int step = -1;
  uint32_t actual = 0;
  const char *p = strstr(text, "\"seed\":");
  if (p != NULL) {
    sscanf(p + 7, "%d", &seed);
  }
  p = strstr(text, "\"step\":");
  if (p != NULL) {
    sscanf(p + 7, "%d", &step);
  }
  p = strstr(text, "\"actual\":");
  if (p != NULL) {
    sscanf(p + 9, "%u", &actual);
  }
  if (seed <= 0 || step < 0) {
    printf("REPLAY ERROR: case file lacks seed/step\n");
    return 1;
  }

  g_replay_seed = seed;
  g_replay_step = step;
  g_replay_found = false;
  g_replay_value = 0;
  campaign_recoverable(seed, step + 1);
  if (!g_replay_found) {
    printf("REPLAY ERROR: seed %d step %d was never reached\n", seed, step);
    return 1;
  }
  if (g_replay_value != actual) {
    printf("REPLAY MISMATCH: seed %d step %d recorded %u, reproduced %u\n", seed, step, actual,
           g_replay_value);
    return 1;
  }
  printf("REPLAY OK: seed %d step %d value %u\n", seed, step, actual);
  return 0;
}

int test_replay_main(int argc, char **argv) {
  if (argc < 1) {
    printf("usage: runner Replay <case.json>\n");
    return 2;
  }
  return replay_file(argv[0]);
}

/* ---- tests ---- */

static void test_counterexample_capture(void) {
  CAMPAIGN_MKDIR("test/boot_journal/build");
  CAMPAIGN_MKDIR(ARTIFACT_DIR);
  flash_image_t input;
  flash_image_t interrupted;
  flash_image_t recovered;
  memset(&input, 0x11, sizeof(input));
  memset(&interrupted, 0x22, sizeof(interrupted));
  memset(&recovered, 0x33, sizeof(recovered));
  CHECK(campaign_capture(7, 13, "power_cut", 42u, 43u, &input, &interrupted, &recovered,
                         "{\"step\":13}\n"));

  char path[256];
  snprintf(path, sizeof(path), "%s/expected.json", ARTIFACT_DIR);
  FILE *f = fopen(path, "rb");
  CHECK(f != NULL);
  if (f != NULL) {
    char buf[256] = {0};
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    CHECK(n > 0);
    CHECK(strstr(buf, "\"seed\":7") != NULL);
    CHECK(strstr(buf, "\"actual\":43") != NULL);
  }
  snprintf(path, sizeof(path), "%s/input.bin", ARTIFACT_DIR);
  f = fopen(path, "rb");
  CHECK(f != NULL);
  if (f != NULL) {
    uint8_t first = 0;
    CHECK_EQ(fread(&first, 1, 1, f), 1u);
    CHECK_EQ(first, 0x11);
    fclose(f);
  }
  remove("test/boot_journal/build/t6-counterexample/input.bin");
  remove("test/boot_journal/build/t6-counterexample/interrupted.bin");
  remove("test/boot_journal/build/t6-counterexample/recovered.bin");
  remove("test/boot_journal/build/t6-counterexample/trace.jsonl");
  remove("test/boot_journal/build/t6-counterexample/expected.json");
}

static void test_campaign_runs(void) {
  int seeds = g_exhaustive ? 100 : 8;
  int steps = g_exhaustive ? 100 : 40;
  g_planned_injections = g_fired_injections = g_completed_series = g_transfers = g_recoveries =
      g_reached64 = 0;
  campaign_recoverable(seeds, steps);
  CHECK_EQ(g_completed_series, (unsigned)seeds);
  CHECK_EQ(g_planned_injections, g_fired_injections);
  CHECK(g_planned_injections >= (unsigned)seeds); /* at least one real cut per series */
  CHECK(g_transfers >= g_completed_series);       /* every completed series crossed a bank */
  CHECK_EQ(g_reached64, g_completed_series);      /* every completed series reached id 64 */
  CHECK(g_recoveries > 0);

  g_planned_double = g_fired_double = 0;
  campaign_double_faults(g_exhaustive ? 20 : 4, g_exhaustive ? 10 : 6);
  CHECK_EQ(g_planned_double, g_fired_double);
  CHECK(g_planned_double > 0);
  CHECK(g_second_fired > 0); /* a second fault was really injected on a recovery trace */

  campaign_damage(g_exhaustive ? 1024 : 128);

  printf("campaign summary: series=%u injections=%u recoveries=%u transfers=%u reached64=%u double=%u\n",
         g_completed_series, g_fired_injections, g_recoveries, g_transfers, g_reached64, g_fired_double);
}

static void test_replay(void) {
  g_replay_seed = 3;
  g_replay_step = 7;
  g_replay_found = false;
  campaign_recoverable(3, 8);
  CHECK(g_replay_found);
  uint32_t value = g_replay_value;
  g_replay_seed = -1;
  g_replay_step = -1;

  CAMPAIGN_MKDIR("test/boot_journal/build");
  const char *path = "test/boot_journal/build/replay_case.json";
  char json[128];
  snprintf(json, sizeof(json), "{\"seed\":3,\"step\":7,\"actual\":%u}\n", value);
  CHECK(write_text(path, json));
  CHECK_EQ(replay_file(path), 0);

  snprintf(json, sizeof(json), "{\"seed\":3,\"step\":7,\"actual\":%u}\n", value + 1u);
  CHECK(write_text(path, json));
  CHECK_EQ(replay_file(path), 1);
  remove(path);
}

int test_campaign_run(void) {
  int start = test_failures;
  test_counterexample_capture();
  test_campaign_runs();
  test_replay();
  return test_failures - start;
}
