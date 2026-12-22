/*
 * T2: codec tests. Reference records are literal bytes from the approved
 * plan (ARM-12.2 section 3); they are never produced by the code under test.
 */
#include <string.h>

#include "boot_record.h"
#include "test_util.h"

static const boot_binding_t g_binding = {
    .uid = {0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B},
    .installation_id = 0x12345678u,
};

static size_t parse_hex(const char *text, uint8_t *out, size_t capacity) {
  size_t n = 0;
  int hi = -1;
  for (const char *p = text; *p; p++) {
    int v;
    if (*p >= '0' && *p <= '9') {
      v = *p - '0';
    } else if (*p >= 'a' && *p <= 'f') {
      v = *p - 'a' + 10;
    } else if (*p >= 'A' && *p <= 'F') {
      v = *p - 'A' + 10;
    } else {
      continue;
    }
    if (hi < 0) {
      hi = v;
    } else {
      if (n >= capacity) {
        return n;
      }
      out[n++] = (uint8_t)((hi << 4) | v);
      hi = -1;
    }
  }
  return n;
}

typedef struct {
  const char *hex;
  boot_magic_t magic;
  uint32_t generation;
  uint32_t counter;
  uint16_t slot;
} reference_t;

static const reference_t g_references[] = {
    {"42 31 32 48 78 56 34 12 01 00 00 00 00 00 00 00 ff ff ff ff 65 c9 70 92 a7 2f f4 7c 00 00 5a a5",
     BOOT_MAGIC_HEADER, 1, 0, 0},
    {"42 31 32 52 78 56 34 12 01 00 00 00 01 00 00 00 fe ff ff ff 65 c9 70 92 2d 82 7f fb 01 00 5a a5",
     BOOT_MAGIC_ENTRY, 1, 1, 1},
    {"42 31 32 52 78 56 34 12 01 00 00 00 3f 00 00 00 c0 ff ff ff 65 c9 70 92 ef 3a cd ac 3f 00 5a a5",
     BOOT_MAGIC_ENTRY, 1, 63, 63},
    {"42 31 32 48 78 56 34 12 02 00 00 00 3f 00 00 00 c0 ff ff ff 65 c9 70 92 32 db c8 f2 00 00 5a a5",
     BOOT_MAGIC_HEADER, 2, 63, 0},
    {"42 31 32 52 78 56 34 12 02 00 00 00 40 00 00 00 bf ff ff ff 65 c9 70 92 56 25 37 bc 01 00 5a a5",
     BOOT_MAGIC_ENTRY, 2, 64, 1},
    {"42 31 32 48 78 56 34 12 03 00 00 00 7e 00 00 00 81 ff ff ff 65 c9 70 92 ca 17 54 b0 00 00 5a a5",
     BOOT_MAGIC_HEADER, 3, 126, 0},
    {"42 31 32 52 78 56 34 12 03 00 00 00 7f 00 00 00 80 ff ff ff 65 c9 70 92 40 ba df 37 01 00 5a a5",
     BOOT_MAGIC_ENTRY, 3, 127, 1},
};

#define REFERENCE_COUNT (sizeof(g_references) / sizeof(g_references[0]))

static void test_crc_check_value(void) {
  const uint8_t check[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  CHECK_EQ(boot_crc32(check, sizeof(check)), 0xCBF43926u);
  CHECK_EQ(boot_uid_crc(g_binding.uid), 0x9270C965u);
}

static void test_reference_records(void) {
  for (size_t i = 0; i < REFERENCE_COUNT; i++) {
    const reference_t *r = &g_references[i];
    uint8_t ref[BOOT_SLOT_SIZE];
    CHECK_EQ(parse_hex(r->hex, ref, sizeof(ref)), (long long)BOOT_SLOT_SIZE);

    boot_record_fields_t fields = {
        .magic = r->magic, .generation = r->generation, .counter = r->counter, .slot = r->slot};
    uint8_t encoded[BOOT_SLOT_SIZE];
    boot_record_encode(encoded, &fields, &g_binding);
    CHECK(memcmp(encoded, ref, BOOT_SLOT_SIZE) == 0);

    boot_record_decoded_t decoded;
    boot_record_error_t detail = BOOT_RECORD_OK;
    boot_copy_state_t state;
    if (r->magic == BOOT_MAGIC_HEADER) {
      state = boot_record_header_state(ref, &g_binding, &decoded, &detail);
    } else {
      state = boot_record_copy_state(ref, &g_binding, &fields, &decoded, &detail);
    }
    CHECK_EQ(state, BOOT_COPY_V);
    CHECK_EQ(detail, BOOT_RECORD_OK);
    CHECK_EQ(decoded.magic, r->magic);
    CHECK_EQ(decoded.generation, r->generation);
    CHECK_EQ(decoded.counter, r->counter);
    CHECK_EQ(decoded.slot, r->slot);
    CHECK_EQ(decoded.commit, BOOT_COMMIT_VALUE);

    /* The validator must not assume alignment: a slot copied one byte later
     * inside a buffer validates identically. */
    uint8_t shifted[BOOT_SLOT_SIZE + 1];
    memcpy(shifted + 1, ref, BOOT_SLOT_SIZE);
    if (r->magic == BOOT_MAGIC_HEADER) {
      CHECK_EQ(boot_record_header_state(shifted + 1, &g_binding, &decoded, &detail), BOOT_COPY_V);
    } else {
      CHECK_EQ(boot_record_copy_state(shifted + 1, &g_binding, &fields, &decoded, &detail), BOOT_COPY_V);
    }
  }
}

static void test_explicit_little_endian(void) {
  boot_record_fields_t fields = {
      .magic = BOOT_MAGIC_ENTRY, .generation = 0x01020304u, .counter = 0x05060708u, .slot = 0x0A0B};
  uint8_t out[BOOT_SLOT_SIZE];
  boot_record_encode(out, &fields, &g_binding);
  /* generation, counter and its complement, slot are all LE */
  CHECK_EQ(out[8], 0x04);
  CHECK_EQ(out[9], 0x03);
  CHECK_EQ(out[10], 0x02);
  CHECK_EQ(out[11], 0x01);
  CHECK_EQ(out[12], 0x08);
  CHECK_EQ(out[13], 0x07);
  CHECK_EQ(out[14], 0x06);
  CHECK_EQ(out[15], 0x05);
  CHECK_EQ(out[16], 0xF7);
  CHECK_EQ(out[17], 0xF8);
  CHECK_EQ(out[18], 0xF9);
  CHECK_EQ(out[19], 0xFA);
  CHECK_EQ(out[28], 0x0B);
  CHECK_EQ(out[29], 0x0A);
  CHECK_EQ(out[30], 0x5A);
  CHECK_EQ(out[31], 0xA5);
}

static void test_both_copies_independent(void) {
  const reference_t *r = &g_references[1]; /* entry g1 slot01 */
  uint8_t copy0[BOOT_SLOT_SIZE];
  uint8_t copy1[BOOT_SLOT_SIZE];
  parse_hex(r->hex, copy0, sizeof(copy0));
  memcpy(copy1, copy0, sizeof(copy1));
  boot_record_fields_t fields = {
      .magic = r->magic, .generation = r->generation, .counter = r->counter, .slot = r->slot};
  boot_record_decoded_t decoded;
  boot_record_error_t detail;

  CHECK_EQ(boot_record_copy_state(copy0, &g_binding, &fields, &decoded, &detail), BOOT_COPY_V);
  CHECK_EQ(boot_record_copy_state(copy1, &g_binding, &fields, &decoded, &detail), BOOT_COPY_V);

  /* Corrupt only the second mirror: the first one stays valid and the
   * second is X, never silently repaired from the first. */
  copy1[24] ^= 0x01;
  CHECK_EQ(boot_record_copy_state(copy0, &g_binding, &fields, &decoded, &detail), BOOT_COPY_V);
  CHECK_EQ(boot_record_copy_state(copy1, &g_binding, &fields, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_CRC);

  /* A mirror with the body complete but the commit missing is P. */
  copy1[24] ^= 0x01;
  copy1[30] = 0xFF;
  copy1[31] = 0xFF;
  CHECK_EQ(boot_record_copy_state(copy1, &g_binding, &fields, &decoded, &detail), BOOT_COPY_P);
}

static void test_erased_and_ff_fields(void) {
  uint8_t slot[BOOT_SLOT_SIZE];
  memset(slot, 0xFF, sizeof(slot));
  boot_record_decoded_t decoded;
  boot_record_error_t detail;
  boot_record_fields_t header = {.magic = BOOT_MAGIC_HEADER, .generation = 1, .counter = 0, .slot = 0};

  CHECK(boot_slot_is_erased(slot));
  CHECK_EQ(boot_record_header_state(slot, &g_binding, &decoded, &detail), BOOT_COPY_E);
  CHECK_EQ(boot_record_copy_state(slot, &g_binding, &header, &decoded, &detail), BOOT_COPY_E);

  uint8_t valid[BOOT_SLOT_SIZE];
  /* g2 header: its counter is non-zero, so the complement is not already FF. */
  parse_hex(g_references[3].hex, valid, sizeof(valid));

  struct {
    size_t offset;
    size_t length;
    boot_copy_state_t want;
  } cases[] = {
      {0, 4, BOOT_COPY_X},   /* magic */
      {4, 4, BOOT_COPY_X},   /* installation */
      {8, 4, BOOT_COPY_X},   /* generation */
      {12, 4, BOOT_COPY_X},  /* counter */
      {16, 4, BOOT_COPY_X},  /* complement */
      {20, 4, BOOT_COPY_X},  /* UID checksum */
      {24, 4, BOOT_COPY_X},  /* CRC */
      {28, 2, BOOT_COPY_X},  /* slot */
      {30, 2, BOOT_COPY_X},  /* commit: header_state never returns P, an uncommitted header is X */
  };
  for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    uint8_t damaged[BOOT_SLOT_SIZE];
    memcpy(damaged, valid, sizeof(damaged));
    memset(damaged + cases[i].offset, 0xFF, cases[i].length);
    CHECK_EQ(boot_record_header_state(damaged, &g_binding, &decoded, &detail), cases[i].want);
  }

  /* Field-level details. */
  uint8_t damaged[BOOT_SLOT_SIZE];
  memcpy(damaged, valid, sizeof(damaged));
  damaged[0] ^= 0xFF;
  CHECK_EQ(boot_record_header_state(damaged, &g_binding, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_MAGIC);

  memcpy(damaged, valid, sizeof(damaged));
  damaged[4] ^= 0x01;
  CHECK_EQ(boot_record_header_state(damaged, &g_binding, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_INSTALLATION);

  memcpy(damaged, valid, sizeof(damaged));
  damaged[20] ^= 0x01;
  CHECK_EQ(boot_record_header_state(damaged, &g_binding, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_UID);

  memcpy(damaged, valid, sizeof(damaged));
  damaged[16] ^= 0x01;
  CHECK_EQ(boot_record_header_state(damaged, &g_binding, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_COMPLEMENT);

  memcpy(damaged, valid, sizeof(damaged));
  damaged[24] ^= 0x01;
  CHECK_EQ(boot_record_header_state(damaged, &g_binding, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_CRC);
}

static void test_provable_prefix(void) {
  uint8_t expected[BOOT_SLOT_SIZE];
  boot_record_fields_t header = {.magic = BOOT_MAGIC_HEADER, .generation = 1, .counter = 0, .slot = 0};
  boot_record_encode(expected, &header, &g_binding);

  boot_record_decoded_t decoded;
  boot_record_error_t detail;
  uint8_t obs[BOOT_SLOT_SIZE];

  /* Prefix truncated in the middle of the body. */
  memcpy(obs, expected, sizeof(obs));
  memset(obs + 10, 0xFF, sizeof(obs) - 10);
  CHECK_EQ(boot_record_copy_state(obs, &g_binding, &header, &decoded, &detail), BOOT_COPY_P);

  /* A halfword interrupted halfway is still a provable prefix. */
  memcpy(obs, expected, sizeof(obs));
  memset(obs + 12, 0xFF, sizeof(obs) - 12);
  obs[12] = (uint8_t)(expected[12] | 0x0F); /* only some target zeros cleared */
  obs[13] = expected[13];
  CHECK_EQ(boot_record_copy_state(obs, &g_binding, &header, &decoded, &detail), BOOT_COPY_P);

  /* Skipping a halfword that is already FFFF (the complement of 0) does not
   * end the body: later halfwords may still be written. */
  memcpy(obs, expected, sizeof(obs));
  memset(obs + 16, 0xFF, sizeof(obs) - 16);
  memcpy(obs + 20, expected + 20, 2);
  CHECK_EQ(boot_record_copy_state(obs, &g_binding, &header, &decoded, &detail), BOOT_COPY_P);

  /* A hole inside the body is not a prefix. */
  memcpy(obs, expected, sizeof(obs));
  memset(obs + 10, 0xFF, 4);
  memcpy(obs + 14, expected + 14, 4);
  CHECK_EQ(boot_record_copy_state(obs, &g_binding, &header, &decoded, &detail), BOOT_COPY_X);

  /* A body bit that the target never clears is not reachable. */
  memcpy(obs, expected, sizeof(obs));
  obs[4] &= 0xF0; /* clears a bit the target keeps set */
  memset(obs + 6, 0xFF, sizeof(obs) - 6);
  CHECK_EQ(boot_record_copy_state(obs, &g_binding, &header, &decoded, &detail), BOOT_COPY_X);

  /* Commit started before the body is complete is impossible. */
  memcpy(obs, expected, sizeof(obs));
  memset(obs + 10, 0xFF, sizeof(obs) - 10);
  obs[30] = 0x5A;
  obs[31] = 0xA5;
  CHECK_EQ(boot_record_copy_state(obs, &g_binding, &header, &decoded, &detail), BOOT_COPY_X);
}

static void test_wrong_expected_fields(void) {
  uint8_t slot[BOOT_SLOT_SIZE];
  parse_hex(g_references[1].hex, slot, sizeof(slot));
  boot_record_fields_t fields = {.magic = BOOT_MAGIC_ENTRY, .generation = 1, .counter = 1, .slot = 1};
  boot_record_decoded_t decoded;
  boot_record_error_t detail;
  CHECK_EQ(boot_record_copy_state(slot, &g_binding, &fields, &decoded, &detail), BOOT_COPY_V);

  fields.counter = 2;
  CHECK_EQ(boot_record_copy_state(slot, &g_binding, &fields, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_COUNTER);

  fields.counter = 1;
  fields.slot = 2;
  CHECK_EQ(boot_record_copy_state(slot, &g_binding, &fields, &decoded, &detail), BOOT_COPY_X);
  CHECK_EQ(detail, BOOT_RECORD_ERR_SLOT);
}

int test_record_run(void) {
  int start = test_failures;
  test_crc_check_value();
  test_reference_records();
  test_explicit_little_endian();
  test_both_copies_independent();
  test_erased_and_ff_fields();
  test_provable_prefix();
  test_wrong_expected_fields();
  return test_failures - start;
}
