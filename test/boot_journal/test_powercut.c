/*
 * T4: normal boot_id issuance through allocate_once, including a power cut at
 * every program16 of the mirrored pair write.
 */
#include <string.h>

#include "boot_journal.h"
#include "fixtures.h"
#include "flash_model.h"
#include "oracle.h"
#include "test_util.h"

static flash_t g_flash;
static flash_image_t g_image;
static boot_journal_t g_journal;

static bool all_ff(const uint8_t *data, int length);

static void setup_with_provisioning(const flash_image_t *image, bool provisioned) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, image);
  flash_reset_journal(&g_flash);
  boot_storage_t storage = fixture_storage(&g_flash);
  boot_journal_init(&g_journal, &storage, &FIXTURE_BINDING, provisioned);
}

static void setup(const flash_image_t *image) { setup_with_provisioning(image, true); }

static void restart_context(boot_journal_t *j) {
  boot_storage_t storage = fixture_storage(&g_flash);
  boot_journal_init(j, &storage, &FIXTURE_BINDING, true);
}

static boot_inspect_t inspect_now(void) {
  boot_inspect_t r;
  boot_journal_inspect(&g_journal, &r);
  return r;
}

static boot_alloc_t allocate(boot_journal_t *j) {
  boot_alloc_t r;
  boot_journal_allocate_once(j, &r);
  CHECK(!g_flash.journal_overflow);
  return r;
}

static void expect_alloc_ok(uint32_t counter) {
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_OK);
  CHECK_EQ(r.reason, BOOT_REASON_NONE);
  CHECK_EQ(r.counter, counter);
  CHECK_EQ(r.boot_id, ((uint64_t)FIXTURE_BINDING.installation_id << 32) | (uint64_t)counter);
  CHECK(r.valid);
}

static void expect_alloc_lockout(boot_reason_t reason) {
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, reason);
  CHECK(!r.valid);
  CHECK_EQ(r.counter, 0u);
  CHECK_EQ(r.boot_id, 0u);
}

static void write_pair(flash_image_t *image, int bank, int slot, const uint8_t c0[BOOT_SLOT_SIZE],
                       const uint8_t c1[BOOT_SLOT_SIZE]) {
  fixture_write_slot(image, bank * 2, slot, c0);
  fixture_write_slot(image, bank * 2 + 1, slot, c1);
}

static void fill_bank_full(flash_image_t *image, int bank, uint32_t generation) {
  uint32_t previous_limit = 0;
  CHECK(oracle_previous_limit(generation, &previous_limit));
  fixture_write_header(image, bank, generation, previous_limit, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= BOOT_ENTRY_SLOTS; slot++) {
    uint64_t counter = (uint64_t)previous_limit + (uint64_t)slot;
    CHECK(counter <= 0xFFFFFFFEull);
    fixture_write_record(image, bank, slot, generation, (uint32_t)counter, (uint16_t)slot, BOOT_COMMIT_VALUE);
  }
}

static void test_basic_issuance(void) {
  /* F00: factory header -> 1, then the journal continues at 2. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_ok(1);
  boot_inspect_t s = inspect_now();
  CHECK_EQ(s.status, BOOT_STATUS_OK);
  CHECK_EQ(s.plan, BOOT_PLAN_APPEND);
  CHECK_EQ(s.next_counter, 2);

  /* F01 -> 2 */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_ok(2);
  CHECK_EQ(inspect_now().next_counter, 3);

  /* F02: P/E, P/P, V/P, V/V -> first number after the last used slot. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  {
    uint8_t c0[BOOT_SLOT_SIZE];
    uint8_t c1[BOOT_SLOT_SIZE];
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 1, 1, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    memset(c1, 0xFF, sizeof(c1));
    write_pair(&g_image, 0, 1, c0, c1);

    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 2, 2, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    memcpy(c1, c0, sizeof(c1));
    write_pair(&g_image, 0, 2, c0, c1);

    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 3, 3, BOOT_COMMIT_VALUE);
    memcpy(c1, c0, sizeof(c1));
    c1[30] = 0x5A;
    c1[31] = 0xFF;
    write_pair(&g_image, 0, 3, c0, c1);
  }
  fixture_write_record(&g_image, 0, 4, 1, 4, 4, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_ok(5);

  /* F03: 1..62 -> 63 */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= 62; slot++) {
    fixture_write_record(&g_image, 0, slot, 1, (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
  }
  setup(&g_image);
  expect_alloc_ok(63);

  /* F10: slot 63 consumed. The bank is full, so the transfer stage issues
   * the next generation's first number, skipping 63. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= 62; slot++) {
    fixture_write_record(&g_image, 0, slot, 1, (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
  }
  {
    uint8_t c0[BOOT_SLOT_SIZE];
    uint8_t c1[BOOT_SLOT_SIZE];
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 63, 63, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    memset(c1, 0xFF, sizeof(c1));
    write_pair(&g_image, 0, 63, c0, c1);
  }
  setup(&g_image);
  expect_alloc_ok(64);
  CHECK_EQ(inspect_now().next_counter, 65);
}

static void test_counter_boundary(void) {
  const uint32_t generation = 68174085u;
  const uint32_t pred_gen = 68174084u;
  uint32_t previous_limit = 0;
  CHECK(oracle_previous_limit(generation, &previous_limit));

  /* F11: with the correct predecessor, slot 1 used, slot 2 gives FE. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  fixture_write_header(&g_image, 0, generation, previous_limit, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, generation, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_ok(0xFFFFFFFEu);

  /* The pair is now V/V: the next start is exhausted, never wrapped. */
  boot_journal_t next;
  restart_context(&next);
  boot_alloc_t r = allocate(&next);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_COUNTER_EXHAUSTED);
  CHECK(!r.valid);
  CHECK_EQ(r.counter, 0u);
}

static void test_already_attempted(void) {
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_ok(1);

  size_t before = g_flash.journal_len;
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.reason, BOOT_REASON_ALREADY_ATTEMPTED);
  CHECK(!r.valid);
  CHECK_EQ(g_flash.journal_len, before); /* no I/O at all */

  /* After a failure the same context also refuses to retry. */
  fixture_clear(&g_image);
  setup(&g_image);
  expect_alloc_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);
  before = g_flash.journal_len;
  r = allocate(&g_journal);
  CHECK_EQ(r.reason, BOOT_REASON_ALREADY_ATTEMPTED);
  CHECK_EQ(g_flash.journal_len, before);
}

static void test_output_cleared(void) {
  fixture_clear(&g_image);
  setup(&g_image);
  boot_alloc_t dirty;
  memset(&dirty, 0xAA, sizeof(dirty));
  boot_journal_allocate_once(&g_journal, &dirty);
  CHECK_EQ(dirty.status, BOOT_STATUS_LOCKOUT);
  CHECK(!dirty.valid);
  CHECK_EQ(dirty.counter, 0u);
  CHECK_EQ(dirty.generation, 0u);
  CHECK_EQ(dirty.boot_id, 0u);
}

typedef struct {
  int page;
  int offset;
  uint16_t value;
} trace_op_t;

static int capture_trace(trace_op_t *ops, int capacity) {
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
      ops[n].page = page;
      ops[n].offset = offset;
      ops[n].value = value;
      n++;
    }
  }
  return n;
}

/* Power cut at every program16 of the pair write of the first number. The
 * expected next number follows the section 4 table: a started position is
 * consumed, only a completely unchanged first halfword leaves it free. */
static void run_cut_sweep(const flash_image_t *base, uint32_t first_number) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, base);
  flash_reset_journal(&g_flash);
  boot_journal_t j;
  restart_context(&j);
  boot_alloc_t out = allocate(&j);
  CHECK(out.valid);
  CHECK_EQ(out.counter, first_number);

  trace_op_t ops[64];
  int count = capture_trace(ops, 64);
  CHECK(count > 0);
  CHECK(count <= 32); /* at most 32 program16 per mirrored pair */
  if (count < 2) {
    /* Abort: the commit checks below would index out of bounds. */
    test_failures++;
    return;
  }
  CHECK_EQ(ops[count - 2].offset, ops[count - 1].offset);
  CHECK_EQ(ops[count - 2].offset % BOOT_SLOT_SIZE, 30); /* the commit halfword */
  CHECK_EQ(ops[count - 2].page, 0);
  CHECK_EQ(ops[count - 1].page, 1);

  for (int k = 0; k < count; k++) {
    uint16_t observed[3];
    int outcomes = 0;
    if (k >= count - 2) {
      observed[outcomes++] = 0xFFFF;                                  /* nothing changed */
      observed[outcomes++] = (uint16_t)(ops[k].value | 0x00FFu);      /* partial commit */
      observed[outcomes++] = ops[k].value;                            /* complete but failed */
    } else {
      observed[outcomes++] = (uint16_t)(ops[k].value | (uint16_t)(~ops[k].value & 0x0F0Fu));
    }

    for (int o = 0; o < outcomes; o++) {
      flash_init(&g_flash, 0xFF);
      flash_load_image(&g_flash, base);
      flash_reset_journal(&g_flash);
      for (int i = 0; i < k; i++) {
        CHECK_EQ(flash_program16(&g_flash, ops[i].page, ops[i].offset, ops[i].value), FLASH_OK);
      }
      flash_inject_program_result(&g_flash, ops[k].page, ops[k].offset, observed[o]);
      CHECK_EQ(flash_program16(&g_flash, ops[k].page, ops[k].offset, ops[k].value), FLASH_ERR_IO);

      uint32_t expected = (k == 0 && observed[o] == 0xFFFF) ? first_number : first_number + 1;
      boot_journal_t recovered;
      restart_context(&recovered);
      boot_alloc_t rec = allocate(&recovered);
      if (expected > 63u) {
        /* Bank is full: the transfer issues the next generation's number. */
        CHECK_EQ(rec.counter, 64u);
        CHECK(rec.valid);
        boot_journal_t after;
        restart_context(&after);
        boot_alloc_t rec2 = allocate(&after);
        CHECK_EQ(rec2.counter, 65u);
        CHECK(rec2.valid);
      } else {
        CHECK_EQ(rec.counter, expected);
        CHECK(rec.valid);

        /* Monotonic continuation on the next restart (or transfer at 63). */
        boot_journal_t after;
        restart_context(&after);
        boot_alloc_t rec2 = allocate(&after);
        if (expected == 63u) {
          CHECK_EQ(rec2.counter, 64u);
          CHECK(rec2.valid);
        } else {
          CHECK_EQ(rec2.counter, expected + 1);
          CHECK(rec2.valid);
        }
      }
    }
  }
}

static void test_power_cut_at_every_program16(void) {
  /* F00 */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  run_cut_sweep(&g_image, 1);

  /* F01 */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  run_cut_sweep(&g_image, 2);

  /* F03 */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= 62; slot++) {
    fixture_write_record(&g_image, 0, slot, 1, (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
  }
  run_cut_sweep(&g_image, 63);
}

static void test_verify_failure(void) {
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  setup(&g_image);

  /* The first body halfword reports success but stores nothing. */
  boot_inspect_t before = inspect_now();
  int write_slot = before.last_used_slot + 1;
  flash_inject_program_lie(&g_flash, 0, write_slot * BOOT_SLOT_SIZE, 0xFFFF);
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_VERIFY_FAILED);
  CHECK(!r.valid);
  CHECK_EQ(r.counter, 0u);

  /* Nothing was published; the damaged slot is not silently reused either. */
  boot_journal_t next;
  restart_context(&next);
  boot_alloc_t r2 = allocate(&next);
  CHECK(!r2.valid);
  CHECK_EQ(r2.counter, 0u);
}

static void test_commit_readback_barrier(void) {
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  const int slot = 2;
  const int commit_offset = slot * BOOT_SLOT_SIZE + 30;

  /* commit 0 reports success but stores a different (reachable) halfword.
   * The pre-commit body compare cannot see this; only the final 32-byte
   * readback of both mirrors can. */
  setup(&g_image);
  flash_inject_program_lie(&g_flash, 0, commit_offset, 0xA5FF);
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_VERIFY_FAILED);
  CHECK(!r.valid);
  CHECK_EQ(r.counter, 0u);

  /* Same lie on commit 1 of the second mirror. */
  setup(&g_image);
  flash_inject_program_lie(&g_flash, 1, commit_offset, 0xA5FF);
  r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_VERIFY_FAILED);
  CHECK(!r.valid);
  CHECK_EQ(r.counter, 0u);

  /* Read error on the final readback: the slot was read once by the scan and
   * once by the pre-commit body compare, so the third read is the last one. */
  setup(&g_image);
  flash_inject_io_error_after(&g_flash, FLASH_OP_READ, 0, slot * BOOT_SLOT_SIZE, 2, 1);
  r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_IO_ERROR);
  CHECK(!r.valid);
  CHECK_EQ(r.counter, 0u);
}

typedef struct {
  int page;
  int offset;
} read_trace_t;

static int capture_reads(read_trace_t *ops, int capacity) {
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
      ops[n].page = page;
      ops[n].offset = offset;
      n++;
    }
  }
  return n;
}

/* Permanent error-injection sweep: every read and every program16 of a real
 * allocate_once run is failed once, in both banks. Each failure must refuse
 * publication; the next context must recover with the exact expected number.
 */
static void run_error_injection(const flash_image_t *base, int bank, uint32_t previous_limit,
                                uint32_t first_number) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, base);
  flash_reset_journal(&g_flash);
  boot_journal_t clean;
  restart_context(&clean);
  boot_alloc_t out = allocate(&clean);
  CHECK(out.valid);
  CHECK_EQ(out.counter, first_number);

  static read_trace_t reads[4096];
  int read_count = capture_reads(reads, 4096);
  trace_op_t progs[64];
  int prog_count = capture_trace(progs, 64);
  CHECK(read_count > 0);
  CHECK(prog_count > 0);

  for (int k = 0; k < read_count; k++) {
    flash_init(&g_flash, 0xFF);
    flash_load_image(&g_flash, base);
    flash_reset_journal(&g_flash);
    int skip = 0;
    for (int i = 0; i < k; i++) {
      if (reads[i].page == reads[k].page && reads[i].offset == reads[k].offset) {
        skip++;
      }
    }
    flash_inject_io_error_after(&g_flash, FLASH_OP_READ, reads[k].page, reads[k].offset, skip, 1);
    boot_journal_t ctx;
    restart_context(&ctx);
    boot_alloc_t r = allocate(&ctx);
    CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
    CHECK_EQ(r.reason, BOOT_REASON_IO_ERROR);
    CHECK(!r.valid);
    CHECK_EQ(r.counter, 0u);

    /* Reads do not change flash: the next boot recovers exactly, or skips
     * the slot if any part of it was already written. */
    int slot = (int)(first_number - previous_limit);
    bool slot_erased = all_ff(g_flash.pages[bank * 2] + slot * BOOT_SLOT_SIZE, BOOT_SLOT_SIZE) &&
                       all_ff(g_flash.pages[bank * 2 + 1] + slot * BOOT_SLOT_SIZE, BOOT_SLOT_SIZE);
    boot_journal_t recovered;
    restart_context(&recovered);
    boot_alloc_t r2 = allocate(&recovered);
    CHECK(r2.valid);
    CHECK_EQ(r2.counter, slot_erased ? first_number : first_number + 1);
  }

  for (int k = 0; k < prog_count; k++) {
    flash_init(&g_flash, 0xFF);
    flash_load_image(&g_flash, base);
    flash_reset_journal(&g_flash);
    flash_inject_io_error(&g_flash, FLASH_OP_PROGRAM16, progs[k].page, progs[k].offset, 1);
    boot_journal_t ctx;
    restart_context(&ctx);
    boot_alloc_t r = allocate(&ctx);
    CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
    CHECK(!r.valid);
    CHECK_EQ(r.counter, 0u);

    /* A repeated call after a real write error does no I/O at all. */
    size_t before = g_flash.journal_len;
    boot_alloc_t again = allocate(&ctx);
    CHECK_EQ(again.reason, BOOT_REASON_ALREADY_ATTEMPTED);
    CHECK_EQ(g_flash.journal_len, before);

    /* Recovery publishes exactly the next number. */
    boot_journal_t recovered;
    restart_context(&recovered);
    boot_alloc_t r2 = allocate(&recovered);
    uint32_t expected = (k == 0) ? first_number : first_number + 1;
    CHECK_EQ(r2.counter, expected);
    CHECK(r2.valid);
  }
}

static void test_direct_error_injection(void) {
  /* Bank A active. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  run_error_injection(&g_image, 0, 0, 2);

  /* Bank B active (predecessor A fully used). */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 1, 1, 2, 64, 1, BOOT_COMMIT_VALUE);
  run_error_injection(&g_image, 1, 63, 65);
}

static void expect_bank_pair(int bank, int slot, boot_magic_t magic, uint32_t generation, uint32_t counter) {
  uint8_t expected[BOOT_SLOT_SIZE];
  oracle_encode(expected, &FIXTURE_BINDING, magic, generation, counter, (uint16_t)slot, BOOT_COMMIT_VALUE);
  CHECK(memcmp(&g_flash.pages[bank * 2][slot * BOOT_SLOT_SIZE], expected, BOOT_SLOT_SIZE) == 0);
  CHECK(memcmp(&g_flash.pages[bank * 2 + 1][slot * BOOT_SLOT_SIZE], expected, BOOT_SLOT_SIZE) == 0);
}

static void expect_no_writes(void) {
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_PROGRAM16), 0u);
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_ERASE), 0u);
}

static void make_consumed_slot(flash_image_t *image, int bank, int slot, uint32_t generation, uint32_t counter) {
  uint8_t c0[BOOT_SLOT_SIZE];
  uint8_t c1[BOOT_SLOT_SIZE];
  oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, generation, counter, (uint16_t)slot, BOOT_COMMIT_VALUE);
  c0[30] = 0xFF;
  c0[31] = 0xFF;
  memset(c1, 0xFF, sizeof(c1));
  fixture_write_slot(image, bank * 2, slot, c0);
  fixture_write_slot(image, bank * 2 + 1, slot, c1);
}

static unsigned total_erases(void) {
  unsigned n = 0;
  for (int i = 0; i < FLASH_PAGE_COUNT; i++) {
    n += g_flash.cumulative_erase_count[i];
  }
  return n;
}

static void check_bank_unchanged(const flash_image_t *base, int bank) {
  for (int copy = 0; copy < 2; copy++) {
    CHECK(memcmp(g_flash.pages[bank * 2 + copy], base->pages[bank * 2 + copy], FLASH_PAGE_SIZE) == 0);
  }
}

static void test_transfer_scenarios(void) {
  /* F04: full A g1, B never used -> first transfer into an erased bank. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  setup(&g_image);
  expect_alloc_ok(64);
  expect_bank_pair(1, 0, BOOT_MAGIC_HEADER, 2, 63);
  expect_bank_pair(1, 1, BOOT_MAGIC_ENTRY, 2, 64);
  check_bank_unchanged(&g_image, 0);
  CHECK_EQ(inspect_now().next_counter, 65);

  /* F04 variants: internal consumed gaps, and slot 63 consumed. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  make_consumed_slot(&g_image, 0, 5, 1, 5);
  setup(&g_image);
  expect_alloc_ok(64);

  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  make_consumed_slot(&g_image, 0, 63, 1, 63);
  setup(&g_image);
  expect_alloc_ok(64);

  /* F05: full B g2, used A g1 -> real erase of the non-empty A. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  setup(&g_image);
  expect_alloc_ok(127);
  expect_bank_pair(0, 0, BOOT_MAGIC_HEADER, 3, 126);
  expect_bank_pair(0, 1, BOOT_MAGIC_ENTRY, 3, 127);
  check_bank_unchanged(&g_image, 1);
  CHECK_EQ(g_flash.cumulative_erase_count[0], 1u);
  CHECK_EQ(g_flash.cumulative_erase_count[1], 1u);
  CHECK_EQ(g_flash.cumulative_erase_count[2], 0u);
  CHECK_EQ(g_flash.cumulative_erase_count[3], 0u);

  /* F05 with slot 63 consumed on both sides. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  make_consumed_slot(&g_image, 0, 63, 1, 63);
  make_consumed_slot(&g_image, 1, 63, 2, 126);
  setup(&g_image);
  expect_alloc_ok(127);

  /* F06: full A g3, used B g2 -> real erase of the non-empty B. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  fill_bank_full(&g_image, 0, 3);
  setup(&g_image);
  expect_alloc_ok(190);
  expect_bank_pair(1, 0, BOOT_MAGIC_HEADER, 4, 189);
  expect_bank_pair(1, 1, BOOT_MAGIC_ENTRY, 4, 190);
  check_bank_unchanged(&g_image, 0);

  /* F06 with slot 63 consumed on both sides. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  fill_bank_full(&g_image, 0, 3);
  make_consumed_slot(&g_image, 0, 63, 3, 189);
  make_consumed_slot(&g_image, 1, 63, 2, 126);
  setup(&g_image);
  expect_alloc_ok(190);

  /* F07: full predecessor and a fresh V/V header -> continue, no erase. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_ok(64);
  expect_bank_pair(1, 1, BOOT_MAGIC_ENTRY, 2, 64);
  CHECK_EQ(g_flash.cumulative_erase_count[0] + g_flash.cumulative_erase_count[1] +
               g_flash.cumulative_erase_count[2] + g_flash.cumulative_erase_count[3], 0u);

  /* F08: first new record V/P -> previous_limit + 2. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  {
    uint8_t body[BOOT_SLOT_SIZE];
    oracle_encode(body, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 2, 64, 1, BOOT_COMMIT_VALUE);
    body[30] = 0x5A;
    body[31] = 0xFF;
    fixture_write_slot(&g_image, 2, 1, body);
    body[30] = 0xFF;
    body[31] = 0xFF;
    fixture_write_slot(&g_image, 3, 1, body);
  }
  setup(&g_image);
  expect_alloc_ok(65);

  /* F09: one V/V in the new bank -> no second transfer. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 1, 1, 2, 64, 1, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_ok(65);
  expect_bank_pair(1, 2, BOOT_MAGIC_ENTRY, 2, 65);
  CHECK_EQ(total_erases(), 0u);

  /* F11a: last representable bank, first id FD then FE, then exhausted. */
  const uint32_t generation = 68174085u;
  const uint32_t pred_gen = 68174084u;
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  setup(&g_image);
  expect_alloc_ok(0xFFFFFFFDu);
  {
    boot_journal_t next;
    restart_context(&next);
    boot_alloc_t r = allocate(&next);
    CHECK_EQ(r.counter, 0xFFFFFFFEu);
    CHECK(r.valid);
    restart_context(&next);
    r = allocate(&next);
    CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
    CHECK_EQ(r.reason, BOOT_REASON_COUNTER_EXHAUSTED);
    CHECK(!r.valid);
  }

  /* F11b: the boundary is already consumed -> exhaustion, no writes. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  fixture_write_header(&g_image, 0, generation, 0xFFFFFFFCu, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, generation, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 2, generation, 0xFFFFFFFEu, 2, BOOT_COMMIT_VALUE);
  setup(&g_image);
  expect_alloc_lockout(BOOT_REASON_COUNTER_EXHAUSTED);
  expect_no_writes();

  /* F11d: header previous_limit FE/FF -> BAD_HEADER, no writes. */
  const uint32_t bad_limits[2] = {0xFFFFFFFEu, 0xFFFFFFFFu};
  for (int i = 0; i < 2; i++) {
    fixture_clear(&g_image);
    fill_bank_full(&g_image, 1, pred_gen);
    fixture_write_header(&g_image, 0, generation, bad_limits[i], BOOT_COMMIT_VALUE);
    setup(&g_image);
    expect_alloc_lockout(BOOT_REASON_BAD_HEADER);
    expect_no_writes();
  }
}

static void test_unprovisioned_resume_through_allocate(void) {
  /* Same snapshots as BJ-9, now through the real allocate_once. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  fill_bank_full(&g_image, 0, 3);
  memset(g_image.pages[2], 0xFF, FLASH_PAGE_SIZE);
  setup_with_provisioning(&g_image, false);
  expect_alloc_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);
  expect_no_writes();

  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  memset(g_image.pages[0], 0xFF, FLASH_PAGE_SIZE);
  setup_with_provisioning(&g_image, false);
  expect_alloc_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);
  expect_no_writes();
}

typedef struct {
  int kind; /* 0 read, 1 program16, 2 erase */
  int page;
  int offset;
  uint16_t value;
} all_op_t;

enum { ALL_READ = 0, ALL_PROG, ALL_ERASE };

static int capture_all(all_op_t *ops, int capacity) {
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
      ops[n++] = (all_op_t){ALL_READ, page, offset, 0};
    } else if (op == FLASH_OP_PROGRAM16) {
      ops[n++] = (all_op_t){ALL_PROG, page, offset, value};
    } else if (op == FLASH_OP_ERASE) {
      ops[n++] = (all_op_t){ALL_ERASE, page, 0, 0};
    }
  }
  return n;
}

static bool all_ff(const uint8_t *data, int length) {
  for (int i = 0; i < length; i++) {
    if (data[i] != 0xFF) {
      return false;
    }
  }
  return true;
}

/* Independent prediction for the transfer snapshot. */
typedef enum {
  SNAP_LOCKOUT = 0,
  SNAP_CLEAN_ROTATE, /* target fully erased: no erase, write header+record */
  SNAP_FULL_ROTATE,  /* old predecessor intact: erase both target pages */
  SNAP_CONTINUE,     /* fresh header: no erase, continue the record */
  SNAP_RESUME        /* page 0 erased, page 1 predecessor: erase page 1 */
} snapshot_class_t;

static snapshot_class_t predict_transfer(int target, uint32_t source_generation,
                                         uint32_t source_previous_limit, uint32_t next_number,
                                         uint32_t *expected) {
  const uint8_t *h0 = g_flash.pages[target * 2];
  const uint8_t *h1 = g_flash.pages[target * 2 + 1];
  oracle_header_t o0 = oracle_read_header(h0, &FIXTURE_BINDING);
  oracle_header_t o1 = oracle_read_header(h1, &FIXTURE_BINDING);
  *expected = next_number;

  if (o0.state == ORACLE_HEADER_E && o1.state == ORACLE_HEADER_E) {
    if (!all_ff(h0, FLASH_PAGE_SIZE) || !all_ff(h1, FLASH_PAGE_SIZE)) {
      return SNAP_LOCKOUT;
    }
    return SNAP_CLEAN_ROTATE;
  }
  if (o0.state == ORACLE_HEADER_V && o1.state == ORACLE_HEADER_V) {
    if (o0.generation != o1.generation || o0.previous_limit != o1.previous_limit) {
      return SNAP_LOCKOUT;
    }
    if (o0.generation == source_generation - 1) {
      /* Current predecessor image, validated independently: the oracle must
       * not rely on knowing the pre-transfer snapshot. */
      if ((uint64_t)o0.previous_limit + 63 != (uint64_t)source_previous_limit) {
        return SNAP_LOCKOUT;
      }
      if (!oracle_bank_is_full_valid(h0, h1, &FIXTURE_BINDING, o0.generation, o0.previous_limit)) {
        return SNAP_LOCKOUT;
      }
      return SNAP_FULL_ROTATE;
    }
    if (o0.generation == source_generation + 1) {
      /* fresh header: the first record is either untouched or consumed */
      bool slot1_erased = all_ff(h0 + BOOT_SLOT_SIZE, BOOT_SLOT_SIZE) &&
                          all_ff(h1 + BOOT_SLOT_SIZE, BOOT_SLOT_SIZE);
      if (!slot1_erased) {
        *expected = next_number + 1;
      }
      return SNAP_CONTINUE;
    }
    return SNAP_LOCKOUT;
  }
  if (o0.state == ORACLE_HEADER_E && o1.state == ORACLE_HEADER_V) {
    /* Interrupted second erase. Per ARM-12.2 section 4 the remaining mirror
     * must hold all 63 fully valid records of the predecessor range; byte
     * equality with the source page is not enough (it may contain consumed
     * P/E slots). */
    if (!all_ff(h0, FLASH_PAGE_SIZE)) {
      return SNAP_LOCKOUT;
    }
    if (o1.generation != source_generation - 1) {
      return SNAP_LOCKOUT;
    }
    uint64_t old_limit64 = 63ull * ((uint64_t)source_generation - 2);
    if (old_limit64 > 0xFFFFFFFFull) {
      return SNAP_LOCKOUT;
    }
    uint32_t old_limit = (uint32_t)old_limit64;
    if ((uint64_t)old_limit + 63 != (uint64_t)source_previous_limit || o1.previous_limit != old_limit) {
      return SNAP_LOCKOUT;
    }
    for (int slot = 1; slot <= BOOT_ENTRY_SLOTS; slot++) {
      uint8_t expected_record[BOOT_SLOT_SIZE];
      oracle_encode(expected_record, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, source_generation - 1,
                    old_limit + (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
      if (memcmp(h1 + slot * BOOT_SLOT_SIZE, expected_record, BOOT_SLOT_SIZE) != 0) {
        return SNAP_LOCKOUT;
      }
    }
    return SNAP_RESUME;
  }
  return SNAP_LOCKOUT;
}

static int erase_mask_index(int o) {
  static const int quick[] = {0, 256, 512, 768, 1024, 2050, 2051, 2052, 2053, 2054};
  if (g_exhaustive) {
    return o;
  }
  return quick[o];
}

static int erase_mask_total(void) { return g_exhaustive ? 2058 : 10; }

/* Number of erase outcomes: every mask family plus one plain successful erase. */
static int erase_outcome_total(void) { return erase_mask_total() + 1; }

static void erase_mask_for(int index, uint8_t mask[FLASH_PAGE_SIZE]) {
  memset(mask, 0, FLASH_PAGE_SIZE);
  if (index < 1025) {
    memset(mask, 0xFF, (size_t)index * 2); /* prefix of n halfwords */
  } else if (index < 2050) {
    int n = index - 1025;
    memset(mask + (1024 - n) * 2, 0xFF, (size_t)n * 2); /* suffix of n halfwords */
  } else if (index == 2050) {
    memset(mask, 0xAA, FLASH_PAGE_SIZE);
  } else if (index == 2051) {
    mask[0] = 0x01; /* header magic */
  } else if (index == 2052) {
    mask[30] = 0x01; /* header commit */
  } else if (index == 2053) {
    mask[24] = 0x01; /* header CRC */
  } else {
    uint32_t seed = 0x9E3779B9u * (uint32_t)(index - 2053);
    for (int i = 0; i < FLASH_PAGE_SIZE; i++) {
      seed = seed * 1664525u + 1013904223u;
      if (((seed >> 16) & 7u) == 0u) {
        mask[i] = (uint8_t)(seed >> 8);
      }
    }
  }
}

static void run_transfer_sweep(const flash_image_t *base, int source_bank, uint32_t next_number,
                               int expected_trace_erases) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, base);
  flash_reset_journal(&g_flash);
  boot_journal_t j;
  restart_context(&j);
  boot_alloc_t out = allocate(&j);
  CHECK(out.valid);
  CHECK_EQ(out.counter, next_number);

  static all_op_t ops[4096];
  CHECK(g_flash.journal_len < 4096); /* no silent truncation */
  int count = capture_all(ops, 4096);
  CHECK(count > 0);
  int programs = 0;
  int erases = 0;
  for (int i = 0; i < count; i++) {
    if (ops[i].kind == ALL_PROG) programs++;
    if (ops[i].kind == ALL_ERASE) erases++;
  }
  CHECK(programs >= 20);
  CHECK_EQ(erases, expected_trace_erases);

  oracle_header_t source = oracle_read_header(base->pages[source_bank * 2], &FIXTURE_BINDING);
  CHECK_EQ(source.state, ORACLE_HEADER_V);
  int target = 1 - source_bank;

  /* Every read can be the power cut: a read error must always surface. */
  for (int k = 0; k < count; k++) {
    if (ops[k].kind != ALL_READ) {
      continue;
    }
    flash_init(&g_flash, 0xFF);
    flash_load_image(&g_flash, base);
    flash_reset_journal(&g_flash);
    int skip = 0;
    for (int i = 0; i < k; i++) {
      if (ops[i].kind == ALL_READ && ops[i].page == ops[k].page && ops[i].offset == ops[k].offset) {
        skip++;
      }
    }
    flash_inject_io_error_after(&g_flash, FLASH_OP_READ, ops[k].page, ops[k].offset, skip, 1);
    boot_journal_t ctx;
    restart_context(&ctx);
    boot_alloc_t r = allocate(&ctx);
    CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
    CHECK_EQ(r.reason, BOOT_REASON_IO_ERROR);
    CHECK(!r.valid);
    check_bank_unchanged(base, source_bank);

    /* A read error leaves the image as it was: the next boot must be able to
     * continue from that snapshot (or lock out for a partial header). */
    uint32_t expected = 0;
    snapshot_class_t cls = predict_transfer(target, source.generation, source.previous_limit,
                                            next_number, &expected);
    boot_journal_t recovered;
    restart_context(&recovered);
    unsigned programs_before = g_flash.op_count[FLASH_OP_PROGRAM16];
    unsigned erases_before = g_flash.op_count[FLASH_OP_ERASE];
    boot_alloc_t r2 = allocate(&recovered);
    check_bank_unchanged(base, source_bank);
    if (cls == SNAP_LOCKOUT) {
      CHECK(!r2.valid);
      CHECK_EQ(g_flash.op_count[FLASH_OP_PROGRAM16], programs_before);
      CHECK_EQ(g_flash.op_count[FLASH_OP_ERASE], erases_before);
    } else {
      CHECK(r2.valid);
      CHECK_EQ(r2.counter, expected);
    }
  }

  /* Every program16 and erase can be the power cut. */
  for (int k = 0; k < count; k++) {
    if (ops[k].kind == ALL_READ) {
      continue;
    }
    int outcomes = 2;
    if (ops[k].kind == ALL_ERASE) {
      outcomes = erase_outcome_total();
    } else if (ops[k].offset % BOOT_SLOT_SIZE == 30) {
      outcomes = 3; /* commit halfwords also get the complete-but-failed edge */
    }
    for (int o = 0; o < outcomes; o++) {
      flash_init(&g_flash, 0xFF);
      flash_load_image(&g_flash, base);
      flash_reset_journal(&g_flash);
      for (int i = 0; i < k; i++) {
        if (ops[i].kind == ALL_PROG) {
          CHECK_EQ(flash_program16(&g_flash, ops[i].page, ops[i].offset, ops[i].value), FLASH_OK);
        } else if (ops[i].kind == ALL_ERASE) {
          CHECK_EQ(flash_erase_page(&g_flash, ops[i].page), FLASH_OK);
        }
      }
      if (ops[k].kind == ALL_PROG) {
        uint16_t observed;
        if (o == 0) {
          observed = (uint16_t)(ops[k].value | (uint16_t)(~ops[k].value & 0x0F0Fu));
        } else if (o == 1) {
          observed = 0xFFFF;
        } else {
          observed = ops[k].value;
        }
        flash_inject_program_result(&g_flash, ops[k].page, ops[k].offset, observed);
        CHECK_EQ(flash_program16(&g_flash, ops[k].page, ops[k].offset, ops[k].value), FLASH_ERR_IO);
      } else if (o == erase_mask_total()) {
        CHECK_EQ(flash_erase_page(&g_flash, ops[k].page), FLASH_OK);
      } else {
        uint8_t mask[FLASH_PAGE_SIZE];
        erase_mask_for(erase_mask_index(o), mask);
        flash_inject_erase_mask(&g_flash, ops[k].page, mask);
        CHECK_EQ(flash_erase_page(&g_flash, ops[k].page), FLASH_ERR_IO);
      }

      uint8_t header_before0[BOOT_SLOT_SIZE];
      uint8_t header_before1[BOOT_SLOT_SIZE];
      memcpy(header_before0, g_flash.pages[target * 2], BOOT_SLOT_SIZE);
      memcpy(header_before1, g_flash.pages[target * 2 + 1], BOOT_SLOT_SIZE);

      uint32_t expected = 0;
      snapshot_class_t cls = predict_transfer(target, source.generation, source.previous_limit,
                                              next_number, &expected);
      unsigned programs_before = g_flash.op_count[FLASH_OP_PROGRAM16];
      unsigned erases_before = g_flash.op_count[FLASH_OP_ERASE];
      boot_journal_t ctx;
      restart_context(&ctx);
      boot_alloc_t r = allocate(&ctx);
      check_bank_unchanged(base, source_bank);
      if (cls == SNAP_LOCKOUT) {
        CHECK(!r.valid);
        CHECK_EQ(g_flash.op_count[FLASH_OP_PROGRAM16], programs_before);
        CHECK_EQ(g_flash.op_count[FLASH_OP_ERASE], erases_before);
      } else {
        CHECK(r.valid);
        CHECK_EQ(r.counter, expected);
        unsigned erase_delta = g_flash.op_count[FLASH_OP_ERASE] - erases_before;
        int want_erases = (cls == SNAP_FULL_ROTATE) ? 2 : (cls == SNAP_RESUME ? 1 : 0);
        CHECK_EQ(erase_delta, (unsigned)want_erases);
        if (cls == SNAP_CONTINUE) {
          /* an existing V/V header is continued, never rewritten */
          CHECK(memcmp(g_flash.pages[target * 2], header_before0, BOOT_SLOT_SIZE) == 0);
          CHECK(memcmp(g_flash.pages[target * 2 + 1], header_before1, BOOT_SLOT_SIZE) == 0);
        }
        /* Section 5.3 step 4: another restart continues monotonically. */
        boot_journal_t after;
        restart_context(&after);
        boot_alloc_t r2 = allocate(&after);
        CHECK_EQ(r2.counter, expected + 1);
        CHECK(r2.valid);
      }
    }
  }
}

static void test_transfer_power_cuts(void) {
  /* Real erase of a non-empty A, then of a non-empty B. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  run_transfer_sweep(&g_image, 1, 127, 2);

  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  fill_bank_full(&g_image, 0, 3);
  run_transfer_sweep(&g_image, 0, 190, 2);

  /* Gapped predecessor: a consumed slot in the bank that will be erased. A
   * resume after erasing page 0 is then forbidden. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  make_consumed_slot(&g_image, 0, 5, 1, 5);
  fill_bank_full(&g_image, 1, 2);
  run_transfer_sweep(&g_image, 1, 127, 2);

  /* Last slot of the predecessor consumed. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  make_consumed_slot(&g_image, 0, 63, 1, 63);
  fill_bank_full(&g_image, 1, 2);
  run_transfer_sweep(&g_image, 1, 127, 2);

  /* First transfer into a clean bank. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  run_transfer_sweep(&g_image, 0, 64, 0);
}

static void test_source_rescan_after_erase(void) {
  /* Corrupt the second read of source slot 63, i.e. the post-erase re-scan of
   * the source bank that guards the header write. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  setup(&g_image);
  flash_inject_read_corruption(&g_flash, 2, 63 * BOOT_SLOT_SIZE, 1, 1, 0x01);
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_AMBIGUOUS_TRANSFER);
  CHECK(!r.valid);
}

static void test_source_never_erased(void) {
  /* Target page 0 crafted as a valid-looking higher generation: the scanner
   * must lock out and never redirect the erase into the real source. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  uint8_t header[BOOT_SLOT_SIZE];
  oracle_encode(header, &FIXTURE_BINDING, BOOT_MAGIC_HEADER, 3, 126, 0, BOOT_COMMIT_VALUE);
  fixture_write_slot(&g_image, 0, 0, header);
  setup(&g_image);
  expect_alloc_lockout(BOOT_REASON_BAD_HEADER);
  expect_no_writes();
  check_bank_unchanged(&g_image, 1);
}

static void test_read_error_then_resume(void) {
  /* Interrupted second erase; a read error during the resume verification
   * must lock out this run but leave the snapshot recoverable. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  memset(g_image.pages[0], 0xFF, FLASH_PAGE_SIZE);
  setup(&g_image);
  flash_inject_io_error(&g_flash, FLASH_OP_READ, 0, 0, 1);
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_IO_ERROR);
  CHECK(!r.valid);

  boot_journal_t next;
  restart_context(&next);
  boot_alloc_t r2 = allocate(&next);
  CHECK_EQ(r2.counter, 127u);
  CHECK(r2.valid);
}

static void test_counter_boundary_powercut(void) {
  const uint32_t generation = 68174085u;
  const uint32_t pred_gen = 68174084u;

  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  fixture_write_header(&g_image, 0, generation, 0xFFFFFFFCu, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, generation, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);

  /* Cut at commit 1 of the FE record: consumed, never wrapped. */
  setup(&g_image);
  flash_inject_program_result(&g_flash, 0, 2 * BOOT_SLOT_SIZE + 30, 0xA5FF);
  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK(!r.valid);
  boot_journal_t next;
  restart_context(&next);
  boot_alloc_t r2 = allocate(&next);
  CHECK_EQ(r2.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r2.reason, BOOT_REASON_COUNTER_EXHAUSTED);

  /* Cut at the first body halfword with no change: slot 2 is still free. */
  setup(&g_image);
  flash_inject_program_result(&g_flash, 0, 2 * BOOT_SLOT_SIZE, 0xFFFF);
  r = allocate(&g_journal);
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  restart_context(&next);
  r2 = allocate(&next);
  CHECK_EQ(r2.counter, 0xFFFFFFFEu);
  CHECK(r2.valid);
}

static void partial_erase_case(int source_bank, uint32_t source_generation, uint32_t next_number,
                               int target_slot, uint8_t mask) {
  uint32_t source_previous_limit = 0;
  CHECK(oracle_previous_limit(source_generation, &source_previous_limit));
  int target = 1 - source_bank;
  uint32_t target_generation = source_generation - 1;
  uint32_t target_previous_limit = 0;
  CHECK(oracle_previous_limit(target_generation, &target_previous_limit));

  fixture_clear(&g_image);
  fill_bank_full(&g_image, source_bank, source_generation);
  fill_bank_full(&g_image, target, target_generation);
  make_consumed_slot(&g_image, target, target_slot, target_generation,
                     target_previous_limit + (uint32_t)target_slot);
  /* A partial erase restores a single bit of the already consumed slot. */
  g_image.pages[target * 2][target_slot * BOOT_SLOT_SIZE + 28] |= mask;

  setup(&g_image);
  uint32_t expected = 0;
  snapshot_class_t cls =
      predict_transfer(target, source_generation, source_previous_limit, next_number, &expected);
  CHECK_EQ(cls, SNAP_FULL_ROTATE);
  CHECK_EQ(expected, next_number);

  boot_alloc_t r = allocate(&g_journal);
  CHECK_EQ(r.counter, next_number);
  CHECK(r.valid);
  boot_journal_t next_ctx;
  restart_context(&next_ctx);
  boot_alloc_t r2 = allocate(&next_ctx);
  CHECK_EQ(r2.counter, next_number + 1);
  CHECK(r2.valid);
}

static void test_partial_erase_reachability(void) {
  /* A -> B (F06) and B -> A (F05): the consumed slot stays reachable. */
  partial_erase_case(0, 3, 190, 63, 0x40);
  partial_erase_case(1, 2, 127, 63, 0x40);

  /* Damaging a committed pair must not be accepted. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  g_image.pages[0][30 * BOOT_SLOT_SIZE] |= 0x01; /* committed slot of the target */
  setup(&g_image);
  uint32_t expected = 0;
  CHECK_EQ(predict_transfer(0, 2, 63, 127, &expected), SNAP_LOCKOUT);
  boot_alloc_t r = allocate(&g_journal);
  CHECK(!r.valid);
}

int test_powercut_run(void) {
  int start = test_failures;
  test_basic_issuance();
  test_counter_boundary();
  test_already_attempted();
  test_output_cleared();
  test_power_cut_at_every_program16();
  test_verify_failure();
  test_commit_readback_barrier();
  test_direct_error_injection();
  test_transfer_scenarios();
  test_unprovisioned_resume_through_allocate();
  test_transfer_power_cuts();
  test_source_rescan_after_erase();
  test_source_never_erased();
  test_read_error_then_resume();
  test_counter_boundary_powercut();
  test_partial_erase_reachability();
  return test_failures - start;
}
