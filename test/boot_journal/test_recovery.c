/*
 * T3: scanner tests. Images are built with the independent oracle encoder;
 * every inspect call is checked to perform zero program/erase operations.
 */
#include <string.h>

#include "boot_journal.h"
#include "fixtures.h"
#include "flash_model.h"
#include "oracle.h"
#include "test_util.h"

static flash_t g_flash;
static boot_journal_t g_journal;
static flash_image_t g_image;

static void setup_binding(const flash_image_t *image, const boot_binding_t *binding, bool provisioned) {
  flash_init(&g_flash, 0xFF);
  flash_load_image(&g_flash, image);
  flash_reset_journal(&g_flash);
  boot_storage_t storage = fixture_storage(&g_flash);
  boot_journal_init(&g_journal, &storage, binding, provisioned);
}

static void setup(const flash_image_t *image, bool provisioned) {
  setup_binding(image, &FIXTURE_BINDING, provisioned);
}

/* inspect is pure: every call must leave the write journal empty. */
static boot_inspect_t inspect(void) {
  boot_inspect_t r;
  boot_journal_inspect(&g_journal, &r);
  CHECK(!g_flash.journal_overflow);
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_PROGRAM16), 0u);
  CHECK_EQ(flash_journal_count(&g_flash, FLASH_OP_ERASE), 0u);
  return r;
}

static void expect_ok(boot_plan_t plan, uint32_t next_counter) {
  boot_inspect_t r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_OK);
  CHECK_EQ(r.reason, BOOT_REASON_NONE);
  CHECK_EQ(r.plan, plan);
  CHECK_EQ(r.next_counter, next_counter);
  CHECK(r.valid);
}

static void expect_ok_bank(boot_plan_t plan, uint32_t next_counter, int bank) {
  boot_inspect_t r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_OK);
  CHECK_EQ(r.plan, plan);
  CHECK_EQ(r.next_counter, next_counter);
  CHECK_EQ(r.bank, bank);
  CHECK(r.valid);
}

static void expect_lockout(boot_reason_t reason) {
  boot_inspect_t r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, reason);
  CHECK_EQ(r.plan, BOOT_PLAN_LOCKOUT);
  CHECK(!r.valid);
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

/* Builds a copy of the expected slot in the requested state. */
static void make_copy(uint8_t out[BOOT_SLOT_SIZE], boot_copy_state_t state, uint32_t generation, uint32_t counter,
                      uint16_t slot_number) {
  oracle_encode(out, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, generation, counter, slot_number, BOOT_COMMIT_VALUE);
  switch (state) {
    case BOOT_COPY_E: memset(out, 0xFF, BOOT_SLOT_SIZE); break;
    case BOOT_COPY_P:
      /* Full body, commit not started. */
      out[30] = 0xFF;
      out[31] = 0xFF;
      break;
    case BOOT_COPY_V: break;
    case BOOT_COPY_X: out[24] ^= 0x01; break;
  }
}

static void write_pair(flash_image_t *image, int bank, int slot, const uint8_t c0[BOOT_SLOT_SIZE],
                       const uint8_t c1[BOOT_SLOT_SIZE]) {
  fixture_write_slot(image, bank * 2, slot, c0);
  fixture_write_slot(image, bank * 2 + 1, slot, c1);
}

static void test_oracle_against_literals(void) {
  /* The oracle itself is checked against the literal plan references. */
  struct {
    boot_magic_t magic;
    uint32_t generation;
    uint32_t counter;
    uint16_t slot;
  } fields[FIXTURE_REFERENCE_COUNT] = {
      {BOOT_MAGIC_HEADER, 1, 0, 0}, {BOOT_MAGIC_ENTRY, 1, 1, 1}, {BOOT_MAGIC_ENTRY, 1, 63, 63},
      {BOOT_MAGIC_HEADER, 2, 63, 0}, {BOOT_MAGIC_ENTRY, 2, 64, 1}, {BOOT_MAGIC_HEADER, 3, 126, 0},
      {BOOT_MAGIC_ENTRY, 3, 127, 1},
  };
  for (size_t i = 0; i < FIXTURE_REFERENCE_COUNT; i++) {
    uint8_t bytes[BOOT_SLOT_SIZE];
    oracle_encode(bytes, &FIXTURE_BINDING, fields[i].magic, fields[i].generation, fields[i].counter,
                  fields[i].slot, BOOT_COMMIT_VALUE);
    CHECK(memcmp(bytes, fixture_reference(i), BOOT_SLOT_SIZE) == 0);
  }
  CHECK_EQ(oracle_crc32((const uint8_t *)"123456789", 9), 0xCBF43926u);
}

/* Literal transcription of the mirror table in ARM-12.1 section 2.3:
 * F = free, C = consumed, K = valid pair, L = lockout. */
static void test_sixteen_mirror_pairs(void) {
  static const char table[4][4] = {
      {'F', 'L', 'L', 'L'},
      {'C', 'C', 'L', 'L'},
      {'L', 'C', 'K', 'L'},
      {'L', 'L', 'L', 'L'},
  };
  for (int a = 0; a < 4; a++) {
    for (int b = 0; b < 4; b++) {
      fixture_clear(&g_image);
      fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
      fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
      uint8_t c0[BOOT_SLOT_SIZE];
      uint8_t c1[BOOT_SLOT_SIZE];
      make_copy(c0, (boot_copy_state_t)a, 1, 2, 2);
      make_copy(c1, (boot_copy_state_t)b, 1, 2, 2);
      write_pair(&g_image, 0, 2, c0, c1);

      setup(&g_image, true);
      char want = table[a][b];
      if (want == 'F') {
        expect_ok(BOOT_PLAN_APPEND, 2);
      } else if (want == 'C' || want == 'K') {
        expect_ok(BOOT_PLAN_APPEND, 3);
      } else {
        expect_lockout(BOOT_REASON_INVALID_PAIR);
      }
    }
  }
}

static void test_p_subcases(void) {
  uint8_t expected[BOOT_SLOT_SIZE];
  oracle_encode(expected, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 2, 2, BOOT_COMMIT_VALUE);

  /* P/P, commit 0 started and commit 1 untouched: consumed. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  uint8_t c0[BOOT_SLOT_SIZE];
  uint8_t c1[BOOT_SLOT_SIZE];
  memcpy(c0, expected, sizeof(c0));
  c0[30] = 0x5A;
  c0[31] = 0xFF;
  memcpy(c1, expected, sizeof(c1));
  c1[30] = 0xFF;
  c1[31] = 0xFF;
  write_pair(&g_image, 0, 2, c0, c1);
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 3);

  /* P/P with commit 1 also started: impossible. */
  c1[30] = 0x5A;
  c1[31] = 0xFF;
  write_pair(&g_image, 0, 2, c0, c1);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_INVALID_PAIR);

  /* P/P with commit 0 untouched but commit 1 partial: commit 1 cannot start
   * before commit 0 completes. */
  memcpy(c0, expected, sizeof(c0));
  c0[30] = 0xFF;
  c0[31] = 0xFF;
  memcpy(c1, expected, sizeof(c1));
  c1[30] = 0x5A;
  c1[31] = 0xFF;
  write_pair(&g_image, 0, 2, c0, c1);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_INVALID_PAIR);

  /* P/P where the first copy has an incomplete body: impossible. */
  memcpy(c0, expected, sizeof(c0));
  memset(c0 + 10, 0xFF, sizeof(c0) - 10);
  memcpy(c1, expected, sizeof(c1));
  c1[30] = 0xFF;
  c1[31] = 0xFF;
  write_pair(&g_image, 0, 2, c0, c1);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_INVALID_PAIR);

  /* V/P where the bodies differ (copy 1 is still a reachable prefix). */
  memcpy(c0, expected, sizeof(c0));
  memcpy(c1, expected, sizeof(c1));
  c1[28] |= 0x80; /* extra 1 in the last body halfword the target clears */
  c1[30] = 0xFF;
  c1[31] = 0xFF;
  write_pair(&g_image, 0, 2, c0, c1);
  setup(&g_image, true);
  boot_record_decoded_t decoded;
  boot_record_error_t detail;
  CHECK_EQ(boot_record_copy_state(c1, &FIXTURE_BINDING,
                                  &(boot_record_fields_t){BOOT_MAGIC_ENTRY, 1, 2, 2}, &decoded, &detail),
           BOOT_COPY_P);
  expect_lockout(BOOT_REASON_INVALID_PAIR);

  /* P/E consumes the slot. */
  memcpy(c0, expected, sizeof(c0));
  c0[30] = 0xFF;
  c0[31] = 0xFF;
  memset(c1, 0xFF, sizeof(c1));
  write_pair(&g_image, 0, 2, c0, c1);
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 3);
}

static void test_holes(void) {
  /* V/V, E/E, V/V */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 3, 1, 3, 3, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_HOLE);

  /* E/E, V/V */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 2, 1, 2, 2, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_HOLE);
}

static void test_f12_defects(void) {
  /* Empty image: never a silent first boot. */
  fixture_clear(&g_image);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);

  /* Wrong installation id. */
  boot_binding_t foreign = FIXTURE_BINDING;
  foreign.installation_id = 0xDEADBEEFu;
  fixture_clear(&g_image);
  fixture_write_header_binding(&g_image, 0, &foreign, 1, 0, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_WRONG_BINDING);

  /* Wrong UID. */
  foreign = FIXTURE_BINDING;
  foreign.uid[0] ^= 0xFF;
  fixture_clear(&g_image);
  fixture_write_header_binding(&g_image, 0, &foreign, 1, 0, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_WRONG_BINDING);

  /* Generation conflict: both banks claim generation 1. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_header(&g_image, 1, 1, 0, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_BAD_HEADER);

  /* Non-adjacent generations. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_header(&g_image, 1, 4, 189, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_BAD_HEADER);

  /* Parity: even generation in bank A. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 2, 63, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_BAD_HEADER);

  /* previous_limit does not match the generation. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 2, 0, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_BAD_HEADER);

  /* Corrupted header mirror. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  g_image.pages[0][24] ^= 0x01;
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_BAD_HEADER);

  /* One header mirror written, the other erased: ambiguous transfer. */
  fixture_clear(&g_image);
  {
    uint8_t header[BOOT_SLOT_SIZE];
    oracle_encode(header, &FIXTURE_BINDING, BOOT_MAGIC_HEADER, 1, 0, 0, BOOT_COMMIT_VALUE);
    fixture_write_slot(&g_image, 0, 0, header);
  }
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_AMBIGUOUS_TRANSFER);

  /* Both headers erased but an entry exists: not an empty image. */
  fixture_clear(&g_image);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_BAD_HEADER);

  /* All 63 slots consumed without a single committed pair. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= BOOT_ENTRY_SLOTS; slot++) {
    uint8_t c0[BOOT_SLOT_SIZE];
    uint8_t c1[BOOT_SLOT_SIZE];
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    memset(c1, 0xFF, sizeof(c1));
    write_pair(&g_image, 0, slot, c0, c1);
  }
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_INVALID_PAIR);
}

static void test_sequence_fixtures(void) {
  /* F00: factory header, provisioned input. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 1);

  /* The same bytes without the external provisioning witness lock out. */
  setup(&g_image, false);
  expect_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);

  /* F01: one committed record -> 2. */
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 2);

  /* F02: P/E, P/P, V/P, then V/V -> first number after the last used slot. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  {
    uint8_t c0[BOOT_SLOT_SIZE];
    uint8_t c1[BOOT_SLOT_SIZE];
    /* slot 1: P/E */
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 1, 1, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    memset(c1, 0xFF, sizeof(c1));
    write_pair(&g_image, 0, 1, c0, c1);
    /* slot 2: P/P */
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 2, 2, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    memcpy(c1, c0, sizeof(c1));
    write_pair(&g_image, 0, 2, c0, c1);
    /* slot 3: V/P */
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 3, 3, BOOT_COMMIT_VALUE);
    memcpy(c1, c0, sizeof(c1));
    c1[30] = 0x5A;
    c1[31] = 0xFF;
    write_pair(&g_image, 0, 3, c0, c1);
  }
  fixture_write_record(&g_image, 0, 4, 1, 4, 4, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 5);

  /* F03: A holds 1..62 -> 63. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= 62; slot++) {
    fixture_write_record(&g_image, 0, slot, 1, (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
  }
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 63);

  /* F04: full A generation 1, B never used -> first transfer. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  setup(&g_image, true);
  expect_ok_bank(BOOT_PLAN_ROTATE, 64, 0);

  /* F05: full B generation 2, used A generation 1 -> real erase of A. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  setup(&g_image, true);
  expect_ok_bank(BOOT_PLAN_ROTATE, 127, 1);

  /* F06: full A generation 3, used B generation 2 -> real erase of B. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  fill_bank_full(&g_image, 0, 3);
  setup(&g_image, true);
  expect_ok_bank(BOOT_PLAN_ROTATE, 190, 0);

  /* F07: full predecessor and a fresh V/V header -> continue transfer. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_ok_bank(BOOT_PLAN_CONTINUE_TRANSFER, 64, 1);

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
  setup(&g_image, true);
  expect_ok_bank(BOOT_PLAN_CONTINUE_TRANSFER, 65, 1);

  /* F09: exactly one V/V in the new bank -> no second transfer. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 1, 1, 2, 64, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_ok_bank(BOOT_PLAN_APPEND, 65, 1);

  /* F10: slot 63 interrupted in the active bank -> transfer skips it. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  for (int slot = 1; slot <= 62; slot++) {
    fixture_write_record(&g_image, 0, slot, 1, (uint32_t)slot, (uint16_t)slot, BOOT_COMMIT_VALUE);
  }
  {
    uint8_t c0[BOOT_SLOT_SIZE];
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 63, 63, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    uint8_t c1[BOOT_SLOT_SIZE];
    memset(c1, 0xFF, sizeof(c1));
    write_pair(&g_image, 0, 63, c0, c1);
  }
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_ROTATE, 64);
}

static void test_counter_boundaries(void) {
  const uint32_t generation = 68174085u; /* 63*(g-1) = 0xFFFFFFFC */
  const uint32_t pred_gen = 68174084u;
  uint32_t previous_limit = 0;
  uint32_t pred_limit = 0;
  CHECK(oracle_previous_limit(generation, &previous_limit));
  CHECK_EQ(previous_limit, 0xFFFFFFFCu);
  CHECK(oracle_previous_limit(pred_gen, &pred_limit));
  CHECK_EQ(pred_limit, 0xFFFFFFBDu);

  /* F11: slot 1 consumed -> slot 2 yields FE. The plan requires the correct
   * neighbor, so bank B holds the full predecessor. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  fixture_write_header(&g_image, 0, generation, previous_limit, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, generation, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 0xFFFFFFFEu);

  /* F11b: slot 2 committed -> the next start is exhausted. */
  fixture_write_record(&g_image, 0, 2, generation, 0xFFFFFFFEu, 2, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_COUNTER_EXHAUSTED);

  /* BJ-5: data beyond the representable range is impossible geometry. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  fixture_write_header(&g_image, 0, generation, previous_limit, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, generation, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 63, generation, 0xFFFFFFFFu, 63, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_BAD_HEADER);

  /* F11b: slot 2 visibly consumed (P/E) locks out just the same. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  fixture_write_header(&g_image, 0, generation, previous_limit, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, generation, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);
  {
    uint8_t c0[BOOT_SLOT_SIZE];
    oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, generation, 0xFFFFFFFEu, 2, BOOT_COMMIT_VALUE);
    c0[30] = 0xFF;
    c0[31] = 0xFF;
    uint8_t c1[BOOT_SLOT_SIZE];
    memset(c1, 0xFF, sizeof(c1));
    write_pair(&g_image, 0, 2, c0, c1);
  }
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_COUNTER_EXHAUSTED);

  /* F11a: full predecessor with previous_limit 0xFFFFFFBD rotates into the
   * last bank; first id is FD, then FE. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  setup(&g_image, true);
  expect_ok_bank(BOOT_PLAN_ROTATE, 0xFFFFFFFDu, 1);

  fixture_clear(&g_image);
  fill_bank_full(&g_image, 1, pred_gen);
  fixture_write_header(&g_image, 0, generation, previous_limit, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, generation, 0xFFFFFFFDu, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_ok(BOOT_PLAN_APPEND, 0xFFFFFFFEu);

  fixture_write_record(&g_image, 0, 2, generation, 0xFFFFFFFEu, 2, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_COUNTER_EXHAUSTED);

  /* F11d: header claims previous_limit FE or FF -> BAD_HEADER, no writes. */
  const uint32_t bad_limits[2] = {0xFFFFFFFEu, 0xFFFFFFFFu};
  for (int i = 0; i < 2; i++) {
    fixture_clear(&g_image);
    fill_bank_full(&g_image, 1, pred_gen);
    fixture_write_header(&g_image, 0, generation, bad_limits[i], BOOT_COMMIT_VALUE);
    setup(&g_image, true);
    expect_lockout(BOOT_REASON_BAD_HEADER);
  }
}

static void test_arithmetic_rejects_before_narrowing(void) {
  /* F11c: next_limit would be 0x10000003B; it must never be truncated to 0x3B. */
  uint32_t next_generation = 0xDEADBEEFu;
  uint32_t next_limit = 0xDEADBEEFu;
  CHECK(!boot_journal_next_generation(68174085u, 0xFFFFFFFCu, &next_generation, &next_limit));
  CHECK_EQ(next_generation, 0xDEADBEEFu);
  CHECK_EQ(next_limit, 0xDEADBEEFu);

  /* F11d arithmetic without the scanner, for FE and FF. */
  const uint32_t bad_limits[2] = {0xFFFFFFFEu, 0xFFFFFFFFu};
  for (int i = 0; i < 2; i++) {
    uint32_t counter = 0;
    CHECK(!boot_journal_counter_allowed(bad_limits[i], 1, &counter));
    CHECK(!boot_journal_next_generation(68174085u, bad_limits[i], &next_generation, &next_limit));
  }

  /* F11a boundary: FC + 63 is representable and equals 63*g, FD and FE fit. */
  uint32_t counter = 0;
  CHECK(boot_journal_next_generation(68174084u, 0xFFFFFFBDu, &next_generation, &next_limit));
  CHECK_EQ(next_generation, 68174085u);
  CHECK_EQ(next_limit, 0xFFFFFFFCu);
  CHECK(boot_journal_counter_allowed(0xFFFFFFFCu, 1, &counter));
  CHECK_EQ(counter, 0xFFFFFFFDu);
  CHECK(boot_journal_counter_allowed(0xFFFFFFFCu, 2, &counter));
  CHECK_EQ(counter, 0xFFFFFFFEu);
  CHECK(!boot_journal_counter_allowed(0xFFFFFFFCu, 3, &counter));
  CHECK(!boot_journal_counter_allowed(0xFFFFFFFCu, 63, &counter));
  /* F11c: no snapshot can reach ROTATE here because slots 3..63 are already
   * unrepresentable, so the rejection above is the complete check. */
}

static void test_read_errors(void) {
  /* A header read failure is an I/O error, not an empty bank. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  flash_inject_io_error(&g_flash, FLASH_OP_READ, 0, 0, 1);
  expect_lockout(BOOT_REASON_IO_ERROR);

  /* An entry read failure inside the active bank. */
  setup(&g_image, true);
  flash_inject_io_error(&g_flash, FLASH_OP_READ, 0, BOOT_SLOT_SIZE, 1);
  expect_lockout(BOOT_REASON_IO_ERROR);

  /* A read failure during the predecessor scan must surface as I/O, not be
   * folded into "predecessor not proven" (ambiguous transfer). */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  flash_inject_io_error(&g_flash, FLASH_OP_READ, 0, BOOT_SLOT_SIZE, 1);
  expect_lockout(BOOT_REASON_IO_ERROR);
}

static void test_provisioning_required(void) {
  /* APPEND */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, false);
  expect_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);

  /* ROTATE */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  setup(&g_image, false);
  expect_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);

  /* CONTINUE_TRANSFER */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  setup(&g_image, false);
  expect_lockout(BOOT_REASON_EMPTY_UNPROVISIONED);
}

static void test_reserved_installation(void) {
  const uint32_t reserved[2] = {0u, 0xFFFFFFFFu};
  boot_binding_t binding = FIXTURE_BINDING;
  for (int i = 0; i < 2; i++) {
    binding.installation_id = reserved[i];
    fixture_clear(&g_image);
    fixture_write_header_binding(&g_image, 0, &binding, 1, 0, BOOT_COMMIT_VALUE);
    setup_binding(&g_image, &binding, true);
    expect_lockout(BOOT_REASON_WRONG_BINDING);
  }
}

static void test_commit_order(void) {
  /* P/E where commit 0 is a partial write (0xA55B): copy 1 is still erased,
   * so commit 0 cannot have started. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  uint8_t c0[BOOT_SLOT_SIZE];
  uint8_t c1[BOOT_SLOT_SIZE];
  oracle_encode(c0, &FIXTURE_BINDING, BOOT_MAGIC_ENTRY, 1, 2, 2, BOOT_COMMIT_VALUE);
  c0[30] = 0x5B;
  c0[31] = 0xA5;
  memset(c1, 0xFF, sizeof(c1));
  write_pair(&g_image, 0, 2, c0, c1);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_INVALID_PAIR);
}

static void test_predecessor_required_on_append(void) {
  /* The predecessor has a gap: the newer bank cannot be trusted. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 0, 1, 1, 1, 1, BOOT_COMMIT_VALUE);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 1, 1, 2, 64, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_AMBIGUOUS_TRANSFER);

  /* The predecessor is full but one record is corrupt. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  g_image.pages[0][5 * BOOT_SLOT_SIZE + 24] ^= 0x01;
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 1, 1, 2, 64, 1, BOOT_COMMIT_VALUE);
  setup(&g_image, true);
  expect_lockout(BOOT_REASON_AMBIGUOUS_TRANSFER);
}

static void test_erase_target_page(void) {
  /* Rotation over a full predecessor: page 0 of the target bank first. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  setup(&g_image, true);
  boot_inspect_t r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_OK);
  CHECK_EQ(r.plan, BOOT_PLAN_ROTATE);
  CHECK_EQ(r.erase_target_page, 0);

  /* Rotation into an already erased bank: nothing to erase. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  setup(&g_image, true);
  r = inspect();
  CHECK_EQ(r.plan, BOOT_PLAN_ROTATE);
  CHECK_EQ(r.erase_target_page, -1);

  /* Interrupted erase with a valid full source and the complete old
   * predecessor still in target page 1: all five section 4 conditions hold,
   * so page 1 is the only page that may be erased next. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  memset(g_image.pages[0], 0xFF, FLASH_PAGE_SIZE);
  setup(&g_image, true);
  r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_OK);
  CHECK_EQ(r.plan, BOOT_PLAN_ROTATE);
  CHECK_EQ(r.next_counter, 127u);
  CHECK_EQ(r.erase_target_page, 1);
  CHECK(r.valid);

  /* Only the A0 header erased: target page 1 is not the full predecessor. */
  fixture_clear(&g_image);
  fixture_write_header(&g_image, 0, 1, 0, BOOT_COMMIT_VALUE);
  fill_bank_full(&g_image, 1, 2);
  memset(g_image.pages[0], 0xFF, FLASH_PAGE_SIZE);
  setup(&g_image, true);
  r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_AMBIGUOUS_TRANSFER);
  CHECK_EQ(r.erase_target_page, -1);
  CHECK(!r.valid);

  /* Source not full: no transfer may be resumed. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fixture_write_header(&g_image, 1, 2, 63, BOOT_COMMIT_VALUE);
  fixture_write_record(&g_image, 1, 1, 2, 64, 1, BOOT_COMMIT_VALUE);
  memset(g_image.pages[0], 0xFF, FLASH_PAGE_SIZE);
  setup(&g_image, true);
  r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.erase_target_page, -1);
  CHECK(!r.valid);

  /* Invariant on plain lockouts too. */
  fixture_clear(&g_image);
  setup(&g_image, true);
  r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.erase_target_page, -1);
}

static void test_unprovisioned_resume_erase(void) {
  /* Bank A is the source (g3). Target page B0 is erased, B1 still holds the
   * g2 predecessor: without the witness this used to authorize erasing B1. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  fill_bank_full(&g_image, 0, 3);
  memset(g_image.pages[2], 0xFF, FLASH_PAGE_SIZE);
  setup(&g_image, false);
  boot_inspect_t r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_EMPTY_UNPROVISIONED);
  CHECK_EQ(r.erase_target_page, -1);
  CHECK(!r.valid);

  /* The same snapshot with the witness is a legal resume of page 3. */
  setup(&g_image, true);
  r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_OK);
  CHECK_EQ(r.plan, BOOT_PLAN_ROTATE);
  CHECK_EQ(r.erase_target_page, 3);

  /* Bank B is the source (g2). Target page A0 is erased, A1 holds g1. */
  fixture_clear(&g_image);
  fill_bank_full(&g_image, 0, 1);
  fill_bank_full(&g_image, 1, 2);
  memset(g_image.pages[0], 0xFF, FLASH_PAGE_SIZE);
  setup(&g_image, false);
  r = inspect();
  CHECK_EQ(r.status, BOOT_STATUS_LOCKOUT);
  CHECK_EQ(r.reason, BOOT_REASON_EMPTY_UNPROVISIONED);
  CHECK_EQ(r.erase_target_page, -1);
  CHECK(!r.valid);
}

int test_recovery_run(void) {
  int start = test_failures;
  test_oracle_against_literals();
  test_sixteen_mirror_pairs();
  test_p_subcases();
  test_holes();
  test_f12_defects();
  test_sequence_fixtures();
  test_counter_boundaries();
  test_arithmetic_rejects_before_narrowing();
  test_read_errors();
  test_provisioning_required();
  test_reserved_installation();
  test_commit_order();
  test_predecessor_required_on_append();
  test_erase_target_page();
  test_unprovisioned_resume_erase();
  return test_failures - start;
}
