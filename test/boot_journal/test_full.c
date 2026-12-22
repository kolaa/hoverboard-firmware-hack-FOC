/*
 * T7 Full profile: exhaustive per-program16 manifest with segmentation.
 *
 * For the seven reference traces of the plan, every reachable program16
 * outcome is enumerated: for a target halfword T the reachable values are all
 * O with (O & T) == T, i.e. 2^popcount(~T & 0xFFFF) outcomes, for both mirrored
 * copies, skipping halfwords that are already FFFF.
 *
 * The manifest is split into N segments. Each segment writes one checkpoint
 * file. Aggregation accepts only a complete tiling of [0, total) with the same
 * manifest hash, no mismatches and the exact expected number of experiences.
 * INCOMPLETE is never reported as PASS.
 */
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#include <direct.h>
#define FULL_MKDIR(p) _mkdir(p)
#else
#include <sys/stat.h>
#define FULL_MKDIR(p) mkdir(p, 0755)
#endif

#include "boot_journal.h"
#include "fixtures.h"
#include "flash_model.h"
#include "oracle.h"
#include "test_util.h"

#define FULL_SEGMENTS_DEFAULT 64
#define FULL_TOTAL_EXPECTED 4279928u

typedef struct {
  int kind; /* 0 read, 1 program16, 2 erase */
  int page;
  int offset;
  uint16_t value;
} full_op_t;

enum { FULL_READ = 0, FULL_PROG, FULL_ERASE };

typedef struct {
  const char *name;
  uint32_t expected_total;
  uint32_t next_number;
  bool exhausted_after_consume;
  flash_image_t base;
  full_op_t ops[2048];
  int op_count;
  int prog_index[128];
  int prog_count;
  uint32_t offset; /* global start of this trace */
} full_fixture_t;

static flash_t g_flash;
static boot_journal_t g_journal;

static void full_setup(const flash_image_t *image) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, image);
  flash_reset_journal(&g_flash);
  boot_storage_t storage = fixture_storage(&g_flash);
  boot_journal_init(&g_journal, &storage, &FIXTURE_BINDING, true);
}

static void full_restart(boot_journal_t *j) {
  boot_storage_t storage = fixture_storage(&g_flash);
  boot_journal_init(j, &storage, &FIXTURE_BINDING, true);
}

static boot_alloc_t full_allocate(boot_journal_t *j) {
  boot_alloc_t r;
  boot_journal_allocate_once(j, &r);
  return r;
}

static void fill_bank_full(flash_image_t *image, int bank, uint32_t generation) {
  uint32_t previous_limit = 0;
  CHECK(oracle_previous_limit(generation, &previous_limit));
  fixture_write_header(image, bank, generation, previous_limit, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= BOOT_ENTRY_SLOTS; slot++) {
    fixture_write_record(image, bank, slot, generation, previous_limit + (uint32_t)slot, (uint16_t)slot,
                         BOOT_COMMIT_VALUE);
  }
}

static void build_fixture(int index, flash_image_t *image) {
  fixture_clear(image);
  switch (index) {
    case 0: /* F00 */
      fixture_write_header(image, 0, 1, 0, BOOT_COMMIT_VALUE);
      break;
    case 1: /* F01 */
      fixture_write_header(image, 0, 1, 0, BOOT_COMMIT_VALUE);
      fixture_write_record(image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
      break;
    case 2: /* F03 */
      fixture_write_header(image, 0, 1, 0, BOOT_COMMIT_VALUE);
      for (int slot = 1; slot <= 62; slot++) {
        fixture_write_record(image, 0, slot, 1, (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
      }
      break;
    case 3: /* F04 */
      fill_bank_full(image, 0, 1);
      break;
    case 4: /* F05 */
      fill_bank_full(image, 0, 1);
      fill_bank_full(image, 1, 2);
      break;
    case 5: /* F06 */
      fill_bank_full(image, 0, 1);
      fill_bank_full(image, 1, 2);
      fill_bank_full(image, 0, 3);
      break;
    default: /* F11 */
      fill_bank_full(image, 1, 68174084u);
      fixture_write_header(image, 0, 68174085u, 0xFFFFFFFCu, BOOT_COMMIT_VALUE);
      fixture_write_record(image, 0, 1, 68174085u, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);
      break;
  }
}

static int capture_ops(full_op_t *ops, int capacity) {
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
    if (op == FLASH_OP_READ) {
      ops[n++] = (full_op_t){FULL_READ, page, offset, 0};
    } else if (op == FLASH_OP_PROGRAM16) {
      ops[n++] = (full_op_t){FULL_PROG, page, offset, value};
    } else if (op == FLASH_OP_ERASE) {
      ops[n++] = (full_op_t){FULL_ERASE, page, 0, 0};
    }
  }
  return n;
}

static uint32_t outcome_count(uint16_t target) {
  return 1u << __builtin_popcount((unsigned)(~target & 0xFFFFu));
}

static const char *full_dir_tag(void) {
  const char *dir = getenv("BOOT_FULL_DIR");
  return (dir != NULL && dir[0] != 0) ? dir : "o2";
}

static const char *full_build_id(void) {
  const char *id = getenv("BOOT_FULL_BUILD_ID");
  return (id != NULL && id[0] != 0) ? id : "local";
}

static uint32_t manifest_hash(const full_fixture_t *m, int count, uint32_t total) {
  uint32_t h = 2166136261u;
  for (const char *p = full_build_id(); *p; p++) {
    h = (h ^ (uint8_t)*p) * 16777619u;
  }
  for (int i = 0; i < count; i++) {
    for (const char *p = m[i].name; *p; p++) {
      h = (h ^ (uint8_t)*p) * 16777619u;
    }
    uint32_t v = m[i].expected_total;
    for (int b = 0; b < 4; b++) {
      h = (h ^ ((v >> (8 * b)) & 0xFF)) * 16777619u;
    }
    /* Bind every captured operation (kind, page, offset, value): a changed
     * build or op sequence invalidates old segment checkpoints. */
    h = (h ^ (uint32_t)m[i].op_count) * 16777619u;
    for (int k = 0; k < m[i].op_count; k++) {
      h = (h ^ (uint32_t)m[i].ops[k].kind) * 16777619u;
      h = (h ^ (uint32_t)m[i].ops[k].page) * 16777619u;
      h = (h ^ (uint32_t)m[i].ops[k].offset) * 16777619u;
      h = (h ^ (uint32_t)m[i].ops[k].value) * 16777619u;
    }
  }
  for (int b = 0; b < 4; b++) {
    h = (h ^ ((total >> (8 * b)) & 0xFF)) * 16777619u;
  }
  return h;
}

static bool build_manifest(full_fixture_t *m, int count, uint32_t *total, uint32_t *hash) {
  static const char *names[7] = {"F00", "F01", "F03", "F04", "F05", "F06", "F11"};
  static const uint32_t expected[7] = {474636u, 476932u, 346048u, 951300u, 824224u, 888576u, 318212u};
  static const uint32_t next_number[7] = {1u, 2u, 63u, 64u, 127u, 190u, 0xFFFFFFFEu};
  static const bool exhausted[7] = {false, false, false, false, false, false, true};
  if (count != 7) {
    return false;
  }
  uint32_t offset = 0;
  for (int i = 0; i < count; i++) {
    m[i].name = names[i];
    m[i].expected_total = expected[i];
    m[i].next_number = next_number[i];
    m[i].exhausted_after_consume = exhausted[i];
    build_fixture(i, &m[i].base);
    full_setup(&m[i].base);
    boot_alloc_t out = full_allocate(&g_journal);
    if (!out.valid) {
      return false;
    }
    m[i].op_count = capture_ops(m[i].ops, 2048);
    m[i].prog_count = 0;
    uint32_t sum = 0;
    for (int k = 0; k < m[i].op_count; k++) {
      if (m[i].ops[k].kind == FULL_PROG) {
        m[i].prog_index[m[i].prog_count++] = k;
        sum += outcome_count(m[i].ops[k].value);
      }
    }
    if (sum != m[i].expected_total) {
      return false; /* the manifest does not match the plan */
    }
    m[i].offset = offset;
    offset += sum;
  }
  *total = offset;
  *hash = manifest_hash(m, count, offset);
  return offset == FULL_TOTAL_EXPECTED;
}

static bool all_ff(const uint8_t *data, int length) {
  for (int i = 0; i < length; i++) {
    if (data[i] != 0xFF) {
      return false;
    }
  }
  return true;
}

static uint32_t raw_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* Independent check of the documented priority: a header that is not fully
 * written can already carry a mismatching installation or UID checksum. */
static bool header_binding_error(const uint8_t *page) {
  if (page[0] != 'B' || page[1] != '1' || page[2] != '2' || page[3] != 'H') {
    return false;
  }
  if (raw_u32(page + 4) != FIXTURE_BINDING.installation_id) {
    return true;
  }
  return raw_u32(page + 20) != oracle_crc32(FIXTURE_BINDING.uid, 12);
}

typedef struct {
  uint32_t experiences;
  uint32_t ok;
  uint32_t lockout;
  uint32_t mismatches;
} full_stats_t;

static void run_experience(const flash_image_t *pre, const full_fixture_t *fixture, const full_op_t *op,
                           uint16_t observed, full_stats_t *stats) {
  memcpy(g_flash.pages, pre->pages, sizeof(pre->pages));
  flash_reset_journal(&g_flash);
  flash_clear_injections(&g_flash);
  flash_inject_program_result(&g_flash, op->page, op->offset, observed);
  if (flash_program16(&g_flash, op->page, op->offset, op->value) != FLASH_ERR_IO) {
    printf("MISMATCH fixture=%s op page=%d offset=%d observed=%04x: injection not applied\n",
           fixture->name, op->page, op->offset, observed);
    stats->mismatches++;
    return;
  }

  int bank = op->page / 2;
  int slot = op->offset / BOOT_SLOT_SIZE;
  bool expect_ok;
  uint32_t expected_counter = 0;
  boot_reason_t expected_reason = BOOT_REASON_NONE;
  if (slot == 0) {
    oracle_header_t h0 = oracle_read_header(g_flash.pages[bank * 2], &FIXTURE_BINDING);
    oracle_header_t h1 = oracle_read_header(g_flash.pages[bank * 2 + 1], &FIXTURE_BINDING);
    bool both_e = h0.state == ORACLE_HEADER_E && h1.state == ORACLE_HEADER_E;
    bool both_v = h0.state == ORACLE_HEADER_V && h1.state == ORACLE_HEADER_V;
    expect_ok = both_e || both_v;
    expected_counter = fixture->next_number;
    if (!expect_ok) {
      bool half = (h0.state == ORACLE_HEADER_E && h1.state == ORACLE_HEADER_V) ||
                  (h0.state == ORACLE_HEADER_V && h1.state == ORACLE_HEADER_E);
      if (half) {
        expected_reason = BOOT_REASON_AMBIGUOUS_TRANSFER;
      } else if (header_binding_error(g_flash.pages[bank * 2]) ||
                 header_binding_error(g_flash.pages[bank * 2 + 1])) {
        expected_reason = BOOT_REASON_WRONG_BINDING;
      } else {
        expected_reason = BOOT_REASON_BAD_HEADER;
      }
    }
  } else {
    bool erased = all_ff(g_flash.pages[bank * 2] + slot * BOOT_SLOT_SIZE, BOOT_SLOT_SIZE) &&
                  all_ff(g_flash.pages[bank * 2 + 1] + slot * BOOT_SLOT_SIZE, BOOT_SLOT_SIZE);
    if (erased) {
      expect_ok = true;
      expected_counter = fixture->next_number;
    } else if (fixture->exhausted_after_consume) {
      expect_ok = false;
      expected_reason = BOOT_REASON_COUNTER_EXHAUSTED;
    } else {
      expect_ok = true;
      expected_counter = fixture->next_number + 1;
    }
  }

  boot_journal_t ctx;
  full_restart(&ctx);
  unsigned programs_before = g_flash.op_count[FLASH_OP_PROGRAM16];
  unsigned erases_before = g_flash.op_count[FLASH_OP_ERASE];
  boot_alloc_t r = full_allocate(&ctx);
  stats->experiences++;
  if (expect_ok) {
    if (r.valid && r.counter == expected_counter) {
      stats->ok++;
    } else {
      printf("MISMATCH fixture=%s page=%d offset=%d observed=%04x: expected %u, got valid=%d counter=%u\n",
             fixture->name, op->page, op->offset, observed, expected_counter, (int)r.valid, r.counter);
      stats->mismatches++;
    }
  } else {
    bool no_writes = g_flash.op_count[FLASH_OP_PROGRAM16] == programs_before &&
                     g_flash.op_count[FLASH_OP_ERASE] == erases_before;
    if (r.status == BOOT_STATUS_LOCKOUT && r.reason == expected_reason && !r.valid && r.counter == 0 &&
        r.boot_id == 0 && no_writes) {
      stats->lockout++;
    } else {
      printf("MISMATCH fixture=%s page=%d offset=%d observed=%04x: expected lockout %d, got status=%d reason=%d counter=%u writes=%d\n",
             fixture->name, op->page, op->offset, observed, (int)expected_reason, (int)r.status,
             (int)r.reason, r.counter, no_writes ? 0 : 1);
      stats->mismatches++;
    }
  }
}

static bool replay_to(const full_fixture_t *fixture, int op_index) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, &fixture->base);
  flash_reset_journal(&g_flash);
  for (int i = 0; i < op_index; i++) {
    const full_op_t *op = &fixture->ops[i];
    if (op->kind == FULL_PROG) {
      if (flash_program16(&g_flash, op->page, op->offset, op->value) != FLASH_OK) {
        return false;
      }
    } else if (op->kind == FULL_ERASE) {
      if (flash_erase_page(&g_flash, op->page) != FLASH_OK) {
        return false;
      }
    }
  }
  return true;
}

static void segment_dir(char *out, size_t size) {
  snprintf(out, size, "test/boot_journal/build/full_%s", full_dir_tag());
  FULL_MKDIR(out);
}

static void segment_path(char *out, size_t size, int index, int segments) {
  snprintf(out, size, "test/boot_journal/build/full_%s/segment_%d_of_%d.json", full_dir_tag(), index, segments);
}

static int run_segment(int index, int segments) {
  full_fixture_t manifest[7];
  uint32_t total = 0;
  uint32_t hash = 0;
  if (!build_manifest(manifest, 7, &total, &hash)) {
    printf("MANIFEST MISMATCH: the traces do not match the plan counts\n");
    return 1;
  }
  if (segments <= 0 || index < 0 || index >= segments) {
    printf("invalid segment %d/%d\n", index, segments);
    return 2;
  }
  uint32_t start = (uint32_t)(((uint64_t)total * (uint64_t)index) / (uint64_t)segments);
  uint32_t end = (uint32_t)(((uint64_t)total * (uint64_t)(index + 1)) / (uint64_t)segments);

  full_stats_t stats = {0, 0, 0, 0};
  for (int f = 0; f < 7; f++) {
    full_fixture_t *fx = &manifest[f];
    uint32_t local = 0;
    for (int pi = 0; pi < fx->prog_count; pi++) {
      const full_op_t *op = &fx->ops[fx->prog_index[pi]];
      uint32_t n = outcome_count(op->value);
      uint32_t op_start = fx->offset + local;
      uint32_t op_end = op_start + n;
      local += n;
      uint32_t lo_global = start > op_start ? start : op_start;
      uint32_t hi_global = end < op_end ? end : op_end;
      if (lo_global >= hi_global) {
        continue;
      }
      uint32_t lo = lo_global - op_start;
      uint32_t hi = hi_global - op_start;
      if (!replay_to(fx, fx->prog_index[pi])) {
        printf("MISMATCH replay failed fixture=%s op=%d\n", fx->name, pi);
        stats.mismatches++;
        continue;
      }
      flash_image_t pre;
      flash_save_image(&g_flash, &pre);

      if (lo == 0 && hi == n) {
        uint16_t free_bits = (uint16_t)(~op->value & 0xFFFFu);
        uint16_t sub = 0;
        do {
          run_experience(&pre, fx, op, (uint16_t)(op->value | sub), &stats);
          sub = (uint16_t)((sub - free_bits) & free_bits);
        } while (sub != 0);
      } else {
        uint32_t ordinal = 0;
        for (uint32_t o = 0; o <= 0xFFFFu; o++) {
          if (((uint16_t)o & op->value) != op->value) {
            continue;
          }
          if (ordinal >= lo && ordinal < hi) {
            run_experience(&pre, fx, op, (uint16_t)o, &stats);
          }
          ordinal++;
        }
      }
    }
  }

  char path[256];
  segment_dir(path, sizeof(path));
  segment_path(path, sizeof(path), index, segments);
  FILE *file = fopen(path, "wb");
  if (file == NULL) {
    printf("cannot write %s\n", path);
    return 2;
  }
  fprintf(file,
          "manifest_hash=%08X\nbuild=%s\nsegment=%d\nsegments=%d\nstart=%u\nend=%u\nexperiences=%u\nok=%u\nlockout=%u\nmismatches=%u\n",
          hash, full_build_id(), index, segments, start, end, stats.experiences, stats.ok, stats.lockout,
          stats.mismatches);
  fclose(file);
  printf("segment %d/%d: [%u,%u) experiences=%u ok=%u lockout=%u mismatches=%u\n", index, segments, start,
         end, stats.experiences, stats.ok, stats.lockout, stats.mismatches);
  return stats.mismatches == 0 ? 0 : 1;
}

static bool parse_u32(const char *text, uint32_t *out) {
  if (text == NULL || text[0] < '0' || text[0] > '9') {
    return false; /* rejects empty, leading '-' and other signs/space */
  }
  errno = 0;
  char *end = NULL;
  unsigned long value = strtoul(text, &end, 10);
  if (errno != 0 || end == text || value > 0xFFFFFFFFul) {
    return false;
  }
  while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
    end++;
  }
  if (*end != 0) {
    return false;
  }
  *out = (uint32_t)value;
  return true;
}

static bool parse_hex32(const char *text, uint32_t *out) {
  if (text == NULL || !((text[0] >= '0' && text[0] <= '9') || (text[0] >= 'A' && text[0] <= 'F') ||
                        (text[0] >= 'a' && text[0] <= 'f'))) {
    return false; /* rejects empty and a leading '-' */
  }
  errno = 0;
  char *end = NULL;
  unsigned long value = strtoul(text, &end, 16);
  if (errno != 0 || end == text || value > 0xFFFFFFFFul) {
    return false;
  }
  while (*end == ' ' || *end == '\t' || *end == '\r' || *end == '\n') {
    end++;
  }
  if (*end != 0) {
    return false;
  }
  *out = (uint32_t)value;
  return true;
}

/* Counts of one checkpoint. The sum is formed in uint64 so a wrapped uint32
 * total can never look complete. */
static bool segment_counts_valid(uint32_t exp, uint32_t ok, uint32_t lockout, uint32_t mismatches) {
  return ok <= exp && lockout <= exp && (uint64_t)ok + (uint64_t)lockout == (uint64_t)exp &&
         mismatches == 0;
}

static bool manifest_self_checks(void) {
  bool good = true;
  uint32_t value = 0;
  if (parse_u32("-1", &value)) {
    printf("SELF CHECK FAIL: negative number accepted\n");
    good = false;
  }
  if (parse_u32("4294967296", &value)) {
    printf("SELF CHECK FAIL: 32-bit overflow accepted\n");
    good = false;
  }
  if (!parse_u32("4279928", &value) || value != 4279928u) {
    printf("SELF CHECK FAIL: valid number rejected\n");
    good = false;
  }
  /* The reviewer's formally complete but overflowing checkpoint. */
  if (segment_counts_valid(4279928u, 0xFFFFFFFFu, 4279929u, 0u)) {
    printf("SELF CHECK FAIL: wrapped ok+lockout accepted\n");
    good = false;
  }
  if (!segment_counts_valid(66873u, 66873u, 0u, 0u)) {
    printf("SELF CHECK FAIL: valid counts rejected\n");
    good = false;
  }
  return good;
}

static int aggregate(int segments) {
  if (!manifest_self_checks()) {
    return 1;
  }
  full_fixture_t manifest[7];
  uint32_t total = 0;
  uint32_t hash = 0;
  if (!build_manifest(manifest, 7, &total, &hash)) {
    printf("MANIFEST MISMATCH\n");
    return 1;
  }
  uint32_t next = 0;
  uint32_t experiences = 0;
  uint32_t ok_total = 0;
  uint32_t lockout_total = 0;
  for (int i = 0; i < segments; i++) {
    char path[256];
    segment_path(path, sizeof(path), i, segments);
    FILE *file = fopen(path, "rb");
    if (file == NULL) {
      printf("INCOMPLETE: missing segment %d/%d (%s), manifest total %u\n", i, segments, path, total);
      return 3;
    }
    char line[256];
    uint32_t file_hash = 0;
    uint32_t seg = 0;
    uint32_t segs = 0;
    uint32_t start = 0;
    uint32_t end = 0;
    uint32_t exp = 0;
    uint32_t ok = 0;
    uint32_t lockout = 0;
    uint32_t mismatches = 0;
    char build[128] = {0};
    bool seen_hash = false;
    bool seen_build = false;
    bool seen_seg = false;
    bool seen_segs = false;
    bool seen_start = false;
    bool seen_end = false;
    bool seen_exp = false;
    bool seen_ok = false;
    bool seen_lockout = false;
    bool seen_mismatches = false;
    bool bad = false;
    while (fgets(line, sizeof(line), file) != NULL) {
      char *eq = strchr(line, '=');
      if (eq == NULL) {
        continue;
      }
      *eq = 0;
      const char *key = line;
      const char *value = eq + 1;
      if (strcmp(key, "manifest_hash") == 0) {
        bad |= seen_hash;
        seen_hash = true;
        bad |= !parse_hex32(value, &file_hash);
      } else if (strcmp(key, "build") == 0) {
        bad |= seen_build;
        seen_build = true;
        snprintf(build, sizeof(build), "%s", value);
        char *nl = strpbrk(build, "\r\n");
        if (nl != NULL) {
          *nl = 0;
        }
      } else if (strcmp(key, "segment") == 0) {
        bad |= seen_seg;
        seen_seg = true;
        bad |= !parse_u32(value, &seg);
      } else if (strcmp(key, "segments") == 0) {
        bad |= seen_segs;
        seen_segs = true;
        bad |= !parse_u32(value, &segs);
      } else if (strcmp(key, "start") == 0) {
        bad |= seen_start;
        seen_start = true;
        bad |= !parse_u32(value, &start);
      } else if (strcmp(key, "end") == 0) {
        bad |= seen_end;
        seen_end = true;
        bad |= !parse_u32(value, &end);
      } else if (strcmp(key, "experiences") == 0) {
        bad |= seen_exp;
        seen_exp = true;
        bad |= !parse_u32(value, &exp);
      } else if (strcmp(key, "ok") == 0) {
        bad |= seen_ok;
        seen_ok = true;
        bad |= !parse_u32(value, &ok);
      } else if (strcmp(key, "lockout") == 0) {
        bad |= seen_lockout;
        seen_lockout = true;
        bad |= !parse_u32(value, &lockout);
      } else if (strcmp(key, "mismatches") == 0) {
        bad |= seen_mismatches;
        seen_mismatches = true;
        bad |= !parse_u32(value, &mismatches);
      }
    }
    fclose(file);

    if (bad || !seen_hash || !seen_build || !seen_seg || !seen_segs || !seen_start || !seen_end ||
        !seen_exp || !seen_ok || !seen_lockout || !seen_mismatches) {
      printf("INCOMPLETE: segment %d is missing or has duplicate/malformed mandatory fields\n", i);
      return 3;
    }
    uint32_t want_start = (uint32_t)(((uint64_t)total * (uint64_t)i) / (uint64_t)segments);
    uint32_t want_end = (uint32_t)(((uint64_t)total * (uint64_t)(i + 1)) / (uint64_t)segments);
    if (file_hash != hash || strcmp(build, full_build_id()) != 0 || seg != (uint32_t)i ||
        segs != (uint32_t)segments || start != next || start != want_start || end != want_end) {
      printf("INCOMPLETE: segment %d is inconsistent (hash %08X vs %08X, build '%s' vs '%s', range [%u,%u) vs [%u,%u))\n",
             i, file_hash, hash, build, full_build_id(), start, end, want_start, want_end);
      return 3;
    }
    if (exp != end - start || !segment_counts_valid(exp, ok, lockout, mismatches)) {
      printf("INCOMPLETE: segment %d counts are inconsistent (experiences=%u ok=%u lockout=%u mismatches=%u)\n",
             i, exp, ok, lockout, mismatches);
      return 3;
    }
    next = end;
    experiences += exp;
    ok_total += ok;
    lockout_total += lockout;
  }
  if (next != total || experiences != total || ok_total + lockout_total != total) {
    printf("INCOMPLETE: covered %u experiences ending at %u, manifest is %u\n", experiences, next, total);
    return 3;
  }
  printf("FULL MANIFEST COMPLETE: %u experiences (ok=%u lockout=%u), hash %08X\n", experiences, ok_total,
         lockout_total, hash);
  printf("RESULT PASS\n");
  return 0;
}

int test_full_main(int argc, char **argv) {
  if (argc == 0) {
    full_fixture_t manifest[7];
    uint32_t total = 0;
    uint32_t hash = 0;
    if (!build_manifest(manifest, 7, &total, &hash)) {
      printf("MANIFEST MISMATCH\n");
      return 1;
    }
    printf("FULL MANIFEST: total=%u hash=%08X segments=%d\n", total, hash, FULL_SEGMENTS_DEFAULT);
    int rc = aggregate(FULL_SEGMENTS_DEFAULT);
    if (rc == 3) {
      printf("INCOMPLETE: Full is not covered yet; INCOMPLETE is not PASS\n");
    }
    return rc;
  }
  if (strcmp(argv[0], "aggregate") == 0) {
    int segments = (argc > 1) ? atoi(argv[1]) : FULL_SEGMENTS_DEFAULT;
    return aggregate(segments);
  }
  if (argc == 2) {
    return run_segment(atoi(argv[0]), atoi(argv[1]));
  }
  printf("usage: runner Full [<segment> <count> | aggregate <count>]\n");
  return 2;
}
