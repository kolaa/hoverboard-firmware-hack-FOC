/*
 * Independent RAM model of the four journal pages.
 *
 * The model enforces the physical rules on its own, without asking the
 * portable core: only 1->0 programming of an erased halfword, whole-page
 * erase to 0xFF, explicit bounds checks. Every operation is journaled so
 * tests can assert on the exact sequence and on "no writes at all".
 */
#ifndef BOOT_JOURNAL_FLASH_MODEL_H
#define BOOT_JOURNAL_FLASH_MODEL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define FLASH_PAGE_COUNT 4
#define FLASH_PAGE_SIZE 2048
#define FLASH_TOTAL_SIZE (FLASH_PAGE_COUNT * FLASH_PAGE_SIZE)

typedef struct {
  uint8_t pages[FLASH_PAGE_COUNT][FLASH_PAGE_SIZE];
} flash_image_t;

typedef enum {
  FLASH_OK = 0,
  FLASH_ERR_RANGE,
  FLASH_ERR_ALIGN,
  FLASH_ERR_NOT_ERASED,
  FLASH_ERR_IO
} flash_result_t;

typedef enum { FLASH_OP_READ = 0, FLASH_OP_PROGRAM16, FLASH_OP_ERASE, FLASH_OP_KIND_COUNT } flash_op_t;

typedef struct {
  uint8_t op;
  uint8_t page;
  uint16_t offset;
  uint16_t value;
  uint8_t result;
} flash_journal_entry_t;

#define FLASH_JOURNAL_CAPACITY 16384

typedef struct {
  uint8_t pages[FLASH_PAGE_COUNT][FLASH_PAGE_SIZE];
  flash_journal_entry_t journal[FLASH_JOURNAL_CAPACITY];
  size_t journal_len;
  bool journal_overflow; /* an operation was dropped: the journal is no longer complete */
  unsigned op_count[FLASH_OP_KIND_COUNT];
  unsigned erase_count[FLASH_PAGE_COUNT];
  unsigned cumulative_erase_count[FLASH_PAGE_COUNT]; /* survives flash_reset_journal */

  /* One-shot fault injection. */
  int fail_op;     /* flash_op_t, or -1 */
  int fail_page;   /* page, or -1 for any */
  int fail_offset; /* offset, or -1 for any */
  int fail_skip;   /* matching operations to let pass first */
  int fail_count;  /* remaining matching operations to fail */

  bool program_partial_armed;
  int program_partial_page;
  int program_partial_offset;
  uint16_t program_partial_observed;

  bool program_lie_armed;
  int program_lie_page;
  int program_lie_offset;
  uint16_t program_lie_stored;

  bool read_corrupt_armed;
  int read_corrupt_page;
  int read_corrupt_offset;
  int read_corrupt_skip;
  int read_corrupt_count;
  uint8_t read_corrupt_xor;

  bool erase_partial_armed;
  int erase_partial_page;
  uint8_t erase_partial_mask[FLASH_PAGE_SIZE];
} flash_t;

void flash_init(flash_t *f, uint8_t fill);

/* Bounds-checked primitives. */
flash_result_t flash_read(flash_t *f, int page, int offset, int length, uint8_t *out);
flash_result_t flash_program16(flash_t *f, int page, int offset, uint16_t value);
flash_result_t flash_erase_page(flash_t *f, int page);

/* Whole-image helpers (reproducible slices). */
void flash_save_image(const flash_t *f, flash_image_t *out);
void flash_load_image(flash_t *f, const flash_image_t *img);
bool flash_page_is_all(const flash_t *f, int page, uint8_t value);
bool flash_image_is_all(const flash_image_t *img, uint8_t value);

/* Journal / statistics. */
void flash_reset_journal(flash_t *f);
size_t flash_journal_count(const flash_t *f, int op);
bool flash_journal_op_at(const flash_t *f, size_t index, flash_op_t *op, int *page, int *offset, uint16_t *value,
                         flash_result_t *result);

/* Fault injection. */
void flash_clear_injections(flash_t *f);
void flash_inject_io_error(flash_t *f, flash_op_t op, int page, int offset, int count);
/* Same, but the first `skip` matching operations succeed. */
void flash_inject_io_error_after(flash_t *f, flash_op_t op, int page, int offset, int skip, int count);
void flash_inject_program_result(flash_t *f, int page, int offset, uint16_t observed);
/* Reports success but stores a different (still reachable) halfword. */
void flash_inject_program_lie(flash_t *f, int page, int offset, uint16_t stored);
/* Returns OK but corrupts the data of a read (a lying readback). */
void flash_inject_read_corruption(flash_t *f, int page, int offset, int skip, int count, uint8_t xor_mask);
void flash_inject_erase_mask(flash_t *f, int page, const uint8_t mask[FLASH_PAGE_SIZE]);

#endif /* BOOT_JOURNAL_FLASH_MODEL_H */
