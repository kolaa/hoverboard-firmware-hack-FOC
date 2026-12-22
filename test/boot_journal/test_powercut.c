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

static void setup(const flash_image_t *image) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, image);
  flash_reset_journal(&g_flash);
  boot_storage_t storage = fixture_storage(&g_flash);
  boot_journal_init(&g_journal, &storage, &FIXTURE_BINDING, true);
}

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

static void expect_no_writes(void) {
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_PROGRAM16), 0u);
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_ERASE), 0u);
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

  /* F10: slot 63 consumed. The bank is full, which needs the transfer stage;
   * T4 must refuse without writing anything (no rotation here). */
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
  expect_alloc_lockout(BOOT_REASON_AMBIGUOUS_TRANSFER);
  expect_no_writes();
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
        /* Bank is full: the snapshot must be a clean rotation, not damage,
         * and T4 refuses only because transfers are not implemented yet. */
        CHECK(!rec.valid);
        CHECK_EQ(rec.counter, 0u);
        CHECK_EQ(rec.reason, BOOT_REASON_AMBIGUOUS_TRANSFER);
        boot_inspect_t s = inspect_now();
        CHECK_EQ(s.status, BOOT_STATUS_OK);
        CHECK_EQ(s.plan, BOOT_PLAN_ROTATE);
        CHECK_EQ(s.next_counter, 64u);
        CHECK_EQ(s.erase_target_page, -1); /* target B is fully erased */
      } else {
        CHECK_EQ(rec.counter, expected);
        CHECK(rec.valid);

        /* Monotonic continuation on the next restart (or transfer). */
        boot_journal_t after;
        restart_context(&after);
        boot_alloc_t rec2 = allocate(&after);
        if (expected == 63u) {
          CHECK(!rec2.valid);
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
static void run_error_injection(const flash_image_t *base, uint32_t first_number) {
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
  run_error_injection(&g_image, 2);

  /* Bank B active (predecessor A fully used). */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 1, 1, 2, 64, 1, BOOT_COMMIT_VALUE);
  run_error_injection(&g_image, 65);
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
  return test_failures - start;
}
