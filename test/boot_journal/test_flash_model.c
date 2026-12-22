/*
 * T1: tests of the flash stand itself. These do not involve the journal
 * core at all; they prove that the emulator enforces the physical rules.
 */
#include <string.h>

#include "flash_model.h"
#include "test_util.h"

static flash_t g_flash;
static flash_image_t g_image;

static void test_bounds_and_alignment(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);

  /* Odd address is rejected and changes nothing. */
  CHECK_EQ(flash_program16(f, 0, 1, 0x1234), FLASH_ERR_ALIGN);
  CHECK(flash_page_is_all(f, 0, 0xFF));

  /* Whole page and beyond are range errors. */
  CHECK_EQ(flash_program16(f, 0, 2048, 0x1234), FLASH_ERR_RANGE);
  CHECK_EQ(flash_program16(f, 0, 2046, 0x1234), FLASH_OK);
  CHECK_EQ(flash_program16(f, 0, 2047, 0x1234), FLASH_ERR_RANGE);
  CHECK_EQ(flash_program16(f, 4, 0, 0x1234), FLASH_ERR_RANGE);
  CHECK_EQ(flash_program16(f, -1, 0, 0x1234), FLASH_ERR_RANGE);
  CHECK_EQ(flash_read(f, 0, 2048, 1, (uint8_t[1]){0}), FLASH_ERR_RANGE);
  CHECK_EQ(flash_read(f, 0, 2047, 2, (uint8_t[2]){0}), FLASH_ERR_RANGE);
  CHECK_EQ(flash_read(f, 0, 0, 2048, (uint8_t[2048]){0}), FLASH_OK);
  CHECK_EQ(flash_erase_page(f, 4), FLASH_ERR_RANGE);
}

static void test_only_one_to_zero(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);

  CHECK_EQ(flash_program16(f, 0, 0, 0x00FF), FLASH_OK);
  uint8_t v[2];
  CHECK_EQ(flash_read(f, 0, 0, 2, v), FLASH_OK);
  CHECK_EQ(v[0], 0xFF);
  CHECK_EQ(v[1], 0x00);

  /* Re-programming without an erase is forbidden, even to clear more bits. */
  CHECK_EQ(flash_program16(f, 0, 0, 0x0000), FLASH_ERR_NOT_ERASED);
  /* A 0->1 transition is forbidden. */
  CHECK_EQ(flash_program16(f, 0, 0, 0xFFFF), FLASH_ERR_NOT_ERASED);
  CHECK_EQ(flash_read(f, 0, 0, 2, v), FLASH_OK);
  CHECK_EQ(v[0], 0xFF);
  CHECK_EQ(v[1], 0x00);

  /* After an erase the halfword can be programmed again. */
  CHECK_EQ(flash_erase_page(f, 0), FLASH_OK);
  CHECK_EQ(flash_program16(f, 0, 0, 0xABCD), FLASH_OK);
  CHECK_EQ(flash_read(f, 0, 0, 2, v), FLASH_OK);
  CHECK_EQ(v[0], 0xCD);
  CHECK_EQ(v[1], 0xAB);
}

static void test_partial_program_is_one_to_zero_only(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);

  /* Target 0x0000, interrupted after clearing some bits. */
  flash_inject_program_result(f, 1, 4, 0x0F0F);
  CHECK_EQ(flash_program16(f, 1, 4, 0x0000), FLASH_ERR_IO);
  uint8_t v[2];
  CHECK_EQ(flash_read(f, 1, 4, 2, v), FLASH_OK);
  CHECK_EQ(v[0], 0x0F);
  CHECK_EQ(v[1], 0x0F);

  /* An unreachable outcome is refused, not silently applied: target 0x00FF
   * keeps the low byte at 1, but 0xFF00 has zeros there. */
  flash_inject_program_result(f, 1, 6, 0xFF00);
  CHECK_EQ(flash_program16(f, 1, 6, 0x00FF), FLASH_ERR_RANGE);
  CHECK_EQ(flash_read(f, 1, 6, 2, v), FLASH_OK);
  CHECK_EQ(v[0], 0xFF);
  CHECK_EQ(v[1], 0xFF);
}

static void test_partial_erase_only_zero_to_one(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0x00);
  uint8_t mask[FLASH_PAGE_SIZE];
  memset(mask, 0, sizeof(mask));
  mask[0] = 0x0F;   /* bits 0..3 of byte 0 may become 1 */
  mask[100] = 0x80; /* bit 7 of byte 100 */
  flash_inject_erase_mask(f, 2, mask);
  CHECK_EQ(flash_erase_page(f, 2), FLASH_ERR_IO);
  CHECK_EQ(f->pages[2][0], 0x0F);
  CHECK_EQ(f->pages[2][1], 0x00);
  CHECK_EQ(f->pages[2][100], 0x80);
  CHECK_EQ(f->pages[2][101], 0x00);
  CHECK(flash_page_is_all(f, 0, 0x00));

  /* Full erase yields all ones on exactly one page. */
  CHECK_EQ(flash_erase_page(f, 2), FLASH_OK);
  CHECK(flash_page_is_all(f, 2, 0xFF));
  CHECK(flash_page_is_all(f, 1, 0x00));
}

static void test_read_error_injection(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);
  uint8_t buf[4];
  flash_inject_io_error(f, FLASH_OP_READ, 3, 16, 1);
  CHECK_EQ(flash_read(f, 3, 16, 4, buf), FLASH_ERR_IO);
  /* One-shot: the next read succeeds. */
  CHECK_EQ(flash_read(f, 3, 16, 4, buf), FLASH_OK);

  /* A failing program still leaves the cell erased when nothing was written. */
  flash_inject_io_error(f, FLASH_OP_PROGRAM16, 1, 0, 1);
  CHECK_EQ(flash_program16(f, 1, 0, 0x1234), FLASH_ERR_IO);
  CHECK(flash_page_is_all(f, 1, 0xFF));
}

static void test_journal_records_operations(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);
  flash_reset_journal(f);
  CHECK_EQ(flash_program16(f, 2, 8, 0xBEEF), FLASH_OK);
  CHECK_EQ(flash_read(f, 2, 8, 2, (uint8_t[2]){0}), FLASH_OK);
  CHECK_EQ(flash_erase_page(f, 2), FLASH_OK);
  CHECK_EQ(flash_program16(f, 2, 8, 0x1234), FLASH_OK);

  CHECK_EQ(f->journal_len, 4u);
  CHECK_EQ(flash_journal_count(f, FLASH_OP_PROGRAM16), 2u);
  CHECK_EQ(flash_journal_count(f, FLASH_OP_READ), 1u);
  CHECK_EQ(flash_journal_count(f, FLASH_OP_ERASE), 1u);

  flash_op_t op;
  int page, offset;
  uint16_t value;
  flash_result_t res;
  CHECK(flash_journal_op_at(f, 0, &op, &page, &offset, &value, &res));
  CHECK_EQ(op, FLASH_OP_PROGRAM16);
  CHECK_EQ(page, 2);
  CHECK_EQ(offset, 8);
  CHECK_EQ(value, 0xBEEF);
  CHECK_EQ(res, FLASH_OK);
  CHECK(!flash_journal_op_at(f, 4, &op, &page, &offset, &value, &res));
}

static void test_image_survives_reset(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);
  CHECK_EQ(flash_program16(f, 0, 0, 0x1234), FLASH_OK);
  CHECK_EQ(flash_program16(f, 3, 2046, 0x5678), FLASH_OK);
  flash_save_image(f, &g_image);

  /* "Reset": all RAM state of the old instance is gone, only the image is
   * handed to the new instance. */
  flash_init(f, 0x00);
  CHECK(flash_page_is_all(f, 0, 0x00));
  flash_load_image(f, &g_image);
  CHECK_EQ(f->journal_len, 0u);

  uint8_t v[2];
  CHECK_EQ(flash_read(f, 0, 0, 2, v), FLASH_OK);
  CHECK_EQ(v[0], 0x34);
  CHECK_EQ(v[1], 0x12);
  CHECK_EQ(flash_read(f, 3, 2046, 2, v), FLASH_OK);
  CHECK_EQ(v[0], 0x78);
  CHECK_EQ(v[1], 0x56);

  /* A snapshot is a copy: later writes to the model do not change it. */
  CHECK_EQ(flash_program16(f, 0, 2, 0xAAAA), FLASH_OK);
  flash_image_t again;
  flash_save_image(f, &again);
  CHECK(memcmp(&again, &g_image, sizeof(g_image)) != 0);
}

static void test_erase_semantics(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);
  CHECK_EQ(flash_program16(f, 0, 0, 0x0000), FLASH_OK);
  CHECK_EQ(flash_erase_page(f, 0), FLASH_OK);
  CHECK(flash_page_is_all(f, 0, 0xFF));
  CHECK_EQ(f->erase_count[0], 1u);
  CHECK_EQ(f->erase_count[1], 0u);
}

static void test_journal_overflow_and_cumulative_erase(void) {
  flash_t *f = &g_flash;
  flash_init(f, 0xFF);
  flash_reset_journal(f);
  f->journal_len = FLASH_JOURNAL_CAPACITY;
  CHECK_EQ(flash_program16(f, 0, 0, 0x1234), FLASH_OK);
  CHECK(f->journal_overflow); /* the operation happened but its trace was dropped */
  flash_reset_journal(f);
  CHECK(!f->journal_overflow);
  CHECK_EQ(f->journal_len, 0u);

  /* Erase statistics: per-trace counters reset, cumulative counters do not. */
  CHECK_EQ(flash_erase_page(f, 1), FLASH_OK);
  flash_reset_journal(f);
  CHECK_EQ(f->erase_count[1], 0u);
  CHECK_EQ(f->cumulative_erase_count[1], 1u);
  CHECK_EQ(flash_erase_page(f, 1), FLASH_OK);
  CHECK_EQ(f->erase_count[1], 1u);
  CHECK_EQ(f->cumulative_erase_count[1], 2u);
  CHECK_EQ(f->cumulative_erase_count[0], 0u);
}

int test_flash_model_run(void) {
  int start = test_failures;
  test_bounds_and_alignment();
  test_only_one_to_zero();
  test_partial_program_is_one_to_zero_only();
  test_partial_erase_only_zero_to_one();
  test_read_error_injection();
  test_journal_records_operations();
  test_image_survives_reset();
  test_erase_semantics();
  test_journal_overflow_and_cumulative_erase();
  return test_failures - start;
}
