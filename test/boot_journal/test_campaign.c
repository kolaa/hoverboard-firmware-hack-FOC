/*
 * T6: deterministic campaign, uniqueness history and counterexample capture.
 *
 * The campaign is seeded and reproducible. Every published boot_id is checked
 * against the history of the same seed: strictly increasing and never repeated.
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

static flash_t g_flash;
static flash_image_t g_image;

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

static const char *action_name(uint32_t action) {
  if (action <= 5) {
    return "normal";
  }
  if (action <= 7) {
    return "power_cut";
  }
  if (action == 8) {
    return "read_error";
  }
  if (action == 9) {
    return "corruption";
  }
  if (action == 10) {
    return "service_failure";
  }
  return "double_fault";
}

/* Saves the full reproduction of a violation: the exact bytes and metadata,
 * never a retry. */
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
  snprintf(json, sizeof(json),
           "{\"seed\":%d,\"step\":%d,\"action\":\"%s\",\"expected\":%u,\"actual\":%u}\n", ce->seed, ce->step,
           ce->action, ce->expected, ce->actual);
  snprintf(path, sizeof(path), "%s/expected.json", dir);
  ok = write_text(path, json) && ok;
  return ok;
}

/* Campaign-local violation path: keeps the counterexample metadata, the three
 * snapshots and the trace together. Returns true when all artifacts were
 * written. The campaign stops the seed, it never retries. */
static bool campaign_capture(int seed, int step, const char *action, uint32_t expected, uint32_t actual,
                             const flash_image_t *input, const flash_image_t *interrupted,
                             const flash_image_t *recovered, const char *trace) {
  CAMPAIGN_MKDIR("test/boot_journal/build/t6-counterexample");
  counterexample_t ce = {seed, step, action, expected, actual};
  return capture_counterexample("test/boot_journal/build/t6-counterexample", &ce, input, interrupted, recovered,
                                trace);
}

static void test_counterexample_capture(void) {
  const char *dir = "test/boot_journal/build/t6-counterexample";
  CAMPAIGN_MKDIR(dir);
  flash_image_t input;
  flash_image_t interrupted;
  flash_image_t recovered;
  memset(&input, 0x11, sizeof(input));
  memset(&interrupted, 0x22, sizeof(interrupted));
  memset(&recovered, 0x33, sizeof(recovered));
  /* Through the campaign-local path, exactly as a real violation would. */
  CHECK(campaign_capture(7, 13, "power_cut", 42u, 43u, &input, &interrupted, &recovered,
                         "{\"step\":13}\n"));

  char path[256];
  snprintf(path, sizeof(path), "%s/expected.json", dir);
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
  snprintf(path, sizeof(path), "%s/input.bin", dir);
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

/* Seeded series: normal boots, power cuts, read errors, persistent corruption,
 * service failures and double faults. */
static void test_campaign_sequences(void) {
  int seeds = g_exhaustive ? 100 : 16;
  int steps = g_exhaustive ? 100 : 40;
  uint32_t published[128];
  int published_total = 0;

  for (int seed = 1; seed <= seeds; seed++) {
    fixture_clear(&g_image);
    fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
    uint32_t rng = (uint32_t)seed * 2654435761u + 1u;
    uint32_t last = 0;
    int history = 0;
    int consecutive_lockouts = 0;

    for (int step = 0; step < steps && consecutive_lockouts < 4; step++) {
      load_image(&g_image);
      boot_journal_t j;
      new_context(&j, true);

      uint32_t action = prng(&rng) % 12;
      if (action >= 6 && action <= 7) {
        /* power cut at an arbitrary halfword */
        int page = (int)(prng(&rng) % BOOT_PAGE_COUNT);
        int offset = (int)(prng(&rng) % (BOOT_PAGE_SIZE / 2)) * 2;
        uint16_t partial = (uint16_t)prng(&rng);
        flash_inject_program_result(&g_flash, page, offset, partial);
      } else if (action == 8) {
        /* read error */
        int page = (int)(prng(&rng) % BOOT_PAGE_COUNT);
        int offset = (int)(prng(&rng) % BOOT_SLOTS_PER_PAGE) * BOOT_SLOT_SIZE;
        flash_inject_io_error(&g_flash, FLASH_OP_READ, page, offset, 1);
      } else if (action == 9) {
        /* persistent corruption */
        int page = (int)(prng(&rng) % BOOT_PAGE_COUNT);
        int offset = (int)(prng(&rng) % BOOT_PAGE_SIZE);
        g_image.pages[page][offset] ^= (uint8_t)(1u << (prng(&rng) % 8));
        load_image(&g_image);
      } else if (action == 10) {
        /* service failure: an unprovisioned run must write nothing */
        boot_journal_t service;
        new_context(&service, false);
        boot_alloc_t refused;
        boot_journal_allocate_once(&service, &refused);
        CHECK(!refused.valid);
        CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_PROGRAM16), 0u);
        CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_ERASE), 0u);
        new_context(&j, true);
      } else if (action == 11) {
        /* double fault: a cut plus a read error in the same run */
        int page = (int)(prng(&rng) % BOOT_PAGE_COUNT);
        int offset = (int)(prng(&rng) % (BOOT_PAGE_SIZE / 2)) * 2;
        flash_inject_program_result(&g_flash, page, offset, (uint16_t)prng(&rng));
        int rpage = (int)(prng(&rng) % BOOT_PAGE_COUNT);
        int roffset = (int)(prng(&rng) % BOOT_SLOTS_PER_PAGE) * BOOT_SLOT_SIZE;
        flash_inject_io_error(&g_flash, FLASH_OP_READ, rpage, roffset, 1);
      }

      flash_image_t input;
      memcpy(&input, &g_image, sizeof(input));
      boot_alloc_t out;
      boot_journal_allocate_once(&j, &out);
      flash_save_image(&g_flash, &g_image);
      flash_image_t interrupted;
      memcpy(&interrupted, &g_image, sizeof(interrupted));

      bool violation = false;
      if (out.valid) {
        consecutive_lockouts = 0;
        CHECK(out.counter > last);
        violation = !(out.counter > last);
        for (int i = 0; i < history; i++) {
          CHECK(published[i] != out.counter);
          if (published[i] == out.counter) {
            violation = true;
          }
        }
        if (violation) {
          /* Capture the full reproduction and stop this seed: no retry. */
          boot_journal_t rctx;
          new_context(&rctx, true);
          boot_alloc_t rout;
          boot_journal_allocate_once(&rctx, &rout);
          flash_image_t recovered;
          flash_save_image(&g_flash, &recovered);
          char trace[256];
          snprintf(trace, sizeof(trace),
                   "{\"seed\":%d,\"step\":%d,\"action\":\"%s\",\"expected_gt\":%u,\"actual\":%u,"
                   "\"recovery\":%u,\"recovery_valid\":%d}\n",
                   seed, step, action_name(action), last, out.counter, rout.counter, (int)rout.valid);
          CHECK(campaign_capture(seed, step, action_name(action), last + 1u, out.counter, &input,
                                 &interrupted, &recovered, trace));
          break;
        }
        if (history < (int)(sizeof(published) / sizeof(published[0]))) {
          published[history++] = out.counter;
        }
        last = out.counter;
        published_total++;
      } else {
        consecutive_lockouts++;
      }
    }
  }
  CHECK(published_total >= (g_exhaustive ? 300 : 50));
}

/* Single-bit corruption of a valid header and of the last record, in each
 * mirror: never re-issues an old number, never publishes a bogus one. */
static void test_campaign_corruption(void) {
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);

  const int pages[4] = {0, 1, 0, 1};
  const int slots[4] = {0, 0, 1, 1};
  int step = g_exhaustive ? 1 : 8;
  int attempts = 0;
  for (int region = 0; region < 4; region++) {
    for (int bit = 0; bit < 256; bit += step) {
      load_image(&g_image);
      g_flash.pages[pages[region]][slots[region] * BOOT_SLOT_SIZE + bit / 8] ^= (uint8_t)(1u << (bit % 8));
      boot_journal_t j;
      new_context(&j, true);
      boot_alloc_t out;
      boot_journal_allocate_once(&j, &out);
      if (out.valid) {
        /* the confirmed id 1 is never re-issued; the next number may be
         * skipped when a mirror became a consumed prefix */
        CHECK(out.counter >= 2u);
      } else {
        CHECK_EQ(out.counter, 0u);
        CHECK(!out.valid);
      }
      attempts++;
    }
  }
  CHECK_EQ(attempts, 4 * (256 / step));
}

/* A service failure locks without writes; provisioning the same snapshot
 * lets it continue. */
static void test_campaign_service(void) {
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);

  load_image(&g_image);
  boot_journal_t j;
  new_context(&j, false);
  boot_alloc_t out;
  boot_journal_allocate_once(&j, &out);
  CHECK(!out.valid);
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_PROGRAM16), 0u);
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_ERASE), 0u);

  new_context(&j, true);
  boot_journal_allocate_once(&j, &out);
  CHECK(out.valid);
  CHECK_EQ(out.counter, 2u);
}

int test_campaign_run(void) {
  int start = test_failures;
  test_counterexample_capture();
  test_campaign_sequences();
  test_campaign_corruption();
  test_campaign_service();
  return test_failures - start;
}
