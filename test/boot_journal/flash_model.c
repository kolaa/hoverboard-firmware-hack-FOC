#include "flash_model.h"

#include <string.h>

static bool page_in_range(int page) { return page >= 0 && page < FLASH_PAGE_COUNT; }

static bool span_in_page(int offset, int length) {
  if (offset < 0 || length < 0) {
    return false;
  }
  return (unsigned)offset <= FLASH_PAGE_SIZE && (unsigned)length <= (unsigned)FLASH_PAGE_SIZE - (unsigned)offset;
}

static void journal_add(flash_t *f, flash_op_t op, int page, int offset, uint16_t value, flash_result_t result) {
  if (f->journal_len < FLASH_JOURNAL_CAPACITY) {
    flash_journal_entry_t *e = &f->journal[f->journal_len++];
    e->op = (uint8_t)op;
    e->page = (uint8_t)page;
    e->offset = (uint16_t)offset;
    e->value = value;
    e->result = (uint8_t)result;
  } else {
    f->journal_overflow = true;
  }
}

static bool injection_matches(flash_t *f, flash_op_t op, int page, int offset) {
  if (f->fail_count <= 0 || f->fail_op != (int)op) {
    return false;
  }
  if (f->fail_page >= 0 && f->fail_page != page) {
    return false;
  }
  if (f->fail_offset >= 0 && f->fail_offset != offset) {
    return false;
  }
  if (f->fail_skip > 0) {
    f->fail_skip--;
    return false;
  }
  return true;
}

void flash_init(flash_t *f, uint8_t fill) {
  memset(f, 0, sizeof(*f));
  memset(f->pages, fill, sizeof(f->pages));
  f->fail_op = -1;
  f->fail_page = -1;
  f->fail_offset = -1;
}

flash_result_t flash_read(flash_t *f, int page, int offset, int length, uint8_t *out) {
  f->op_count[FLASH_OP_READ]++;
  if (!page_in_range(page) || !span_in_page(offset, length) || (length > 0 && out == NULL)) {
    journal_add(f, FLASH_OP_READ, page, offset, 0xFFFF, FLASH_ERR_RANGE);
    return FLASH_ERR_RANGE;
  }
  if (injection_matches(f, FLASH_OP_READ, page, offset)) {
    f->fail_count--;
    journal_add(f, FLASH_OP_READ, page, offset, 0xFFFF, FLASH_ERR_IO);
    return FLASH_ERR_IO;
  }
  if (f->read_corrupt_armed && f->read_corrupt_count > 0 && f->read_corrupt_page == page &&
      f->read_corrupt_offset == offset) {
    if (f->read_corrupt_skip > 0) {
      f->read_corrupt_skip--;
    } else {
      f->read_corrupt_count--;
      memcpy(out, &f->pages[page][offset], (size_t)length);
      for (int i = 0; i < length; i++) {
        out[i] ^= f->read_corrupt_xor;
      }
      journal_add(f, FLASH_OP_READ, page, offset, 0xFFFF, FLASH_OK);
      return FLASH_OK;
    }
  }
  if (length > 0) {
    memcpy(out, &f->pages[page][offset], (size_t)length);
  }
  journal_add(f, FLASH_OP_READ, page, offset, 0xFFFF, FLASH_OK);
  return FLASH_OK;
}

flash_result_t flash_program16(flash_t *f, int page, int offset, uint16_t value) {
  f->op_count[FLASH_OP_PROGRAM16]++;
  if (!page_in_range(page) || !span_in_page(offset, 2)) {
    journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_ERR_RANGE);
    return FLASH_ERR_RANGE;
  }
  if ((offset & 1) != 0) {
    journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_ERR_ALIGN);
    return FLASH_ERR_ALIGN;
  }
  uint16_t current = (uint16_t)(f->pages[page][offset] | ((uint16_t)f->pages[page][offset + 1] << 8));
  if (current != 0xFFFF) {
    /* Programming over a non-erased halfword, or re-programming it, is
     * forbidden: an erase is required first. */
    journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_ERR_NOT_ERASED);
    return FLASH_ERR_NOT_ERASED;
  }
  if ((value & (uint16_t)~current) != 0) {
    /* Would require a 0->1 transition. */
    journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_ERR_NOT_ERASED);
    return FLASH_ERR_NOT_ERASED;
  }

  if (injection_matches(f, FLASH_OP_PROGRAM16, page, offset)) {
    f->fail_count--;
    journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_ERR_IO);
    return FLASH_ERR_IO;
  }

  if (f->program_lie_armed && f->program_lie_page == page && f->program_lie_offset == offset) {
    uint16_t stored = f->program_lie_stored;
    f->program_lie_armed = false;
    if ((stored & value) != value) {
      journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_ERR_RANGE);
      return FLASH_ERR_RANGE;
    }
    f->pages[page][offset] = (uint8_t)(stored & 0xFF);
    f->pages[page][offset + 1] = (uint8_t)(stored >> 8);
    journal_add(f, FLASH_OP_PROGRAM16, page, offset, stored, FLASH_OK);
    return FLASH_OK;
  }

  if (f->program_partial_armed && f->program_partial_page == page && f->program_partial_offset == offset) {    uint16_t observed = f->program_partial_observed;
    f->program_partial_armed = false;
    if ((observed & value) != value) {
      /* The injected outcome is not reachable by clearing bits of value. */
      journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_ERR_RANGE);
      return FLASH_ERR_RANGE;
    }
    f->pages[page][offset] = (uint8_t)(observed & 0xFF);
    f->pages[page][offset + 1] = (uint8_t)(observed >> 8);
    journal_add(f, FLASH_OP_PROGRAM16, page, offset, observed, FLASH_ERR_IO);
    return FLASH_ERR_IO;
  }

  f->pages[page][offset] = (uint8_t)(value & 0xFF);
  f->pages[page][offset + 1] = (uint8_t)(value >> 8);
  journal_add(f, FLASH_OP_PROGRAM16, page, offset, value, FLASH_OK);
  return FLASH_OK;
}

flash_result_t flash_erase_page(flash_t *f, int page) {
  f->op_count[FLASH_OP_ERASE]++;
  if (!page_in_range(page)) {
    journal_add(f, FLASH_OP_ERASE, page, 0, 0xFFFF, FLASH_ERR_RANGE);
    return FLASH_ERR_RANGE;
  }
  if (injection_matches(f, FLASH_OP_ERASE, page, 0)) {
    f->fail_count--;
    journal_add(f, FLASH_OP_ERASE, page, 0, 0xFFFF, FLASH_ERR_IO);
    return FLASH_ERR_IO;
  }
  if (f->erase_partial_armed && f->erase_partial_page == page) {
    f->erase_partial_armed = false;
    for (int i = 0; i < FLASH_PAGE_SIZE; i++) {
      f->pages[page][i] |= f->erase_partial_mask[i];
    }
    journal_add(f, FLASH_OP_ERASE, page, 0, 0xFFFF, FLASH_ERR_IO);
    return FLASH_ERR_IO;
  }
  memset(f->pages[page], 0xFF, FLASH_PAGE_SIZE);
  f->erase_count[page]++;
  f->cumulative_erase_count[page]++;
  journal_add(f, FLASH_OP_ERASE, page, 0, 0xFFFF, FLASH_OK);
  return FLASH_OK;
}

void flash_save_image(const flash_t *f, flash_image_t *out) { memcpy(out->pages, f->pages, sizeof(out->pages)); }

void flash_load_image(flash_t *f, const flash_image_t *img) { memcpy(f->pages, img->pages, sizeof(f->pages)); }

bool flash_page_is_all(const flash_t *f, int page, uint8_t value) {
  if (!page_in_range(page)) {
    return false;
  }
  for (int i = 0; i < FLASH_PAGE_SIZE; i++) {
    if (f->pages[page][i] != value) {
      return false;
    }
  }
  return true;
}

bool flash_image_is_all(const flash_image_t *img, uint8_t value) {
  for (int p = 0; p < FLASH_PAGE_COUNT; p++) {
    for (int i = 0; i < FLASH_PAGE_SIZE; i++) {
      if (img->pages[p][i] != value) {
        return false;
      }
    }
  }
  return true;
}

void flash_reset_journal(flash_t *f) {
  f->journal_len = 0;
  f->journal_overflow = false;
  memset(f->op_count, 0, sizeof(f->op_count));
  memset(f->erase_count, 0, sizeof(f->erase_count));
  /* cumulative_erase_count deliberately survives: the long campaign needs it. */
}

size_t flash_journal_count(const flash_t *f, int op) {
  size_t n = 0;
  for (size_t i = 0; i < f->journal_len; i++) {
    if (f->journal[i].op == (uint8_t)op) {
      n++;
    }
  }
  return n;
}

bool flash_journal_op_at(const flash_t *f, size_t index, flash_op_t *op, int *page, int *offset, uint16_t *value,
                         flash_result_t *result) {
  if (index >= f->journal_len) {
    return false;
  }
  const flash_journal_entry_t *e = &f->journal[index];
  *op = (flash_op_t)e->op;
  *page = e->page;
  *offset = e->offset;
  *value = e->value;
  *result = (flash_result_t)e->result;
  return true;
}

void flash_clear_injections(flash_t *f) {
  f->fail_op = -1;
  f->fail_page = -1;
  f->fail_offset = -1;
  f->fail_skip = 0;
  f->fail_count = 0;
  f->program_partial_armed = false;
  f->program_lie_armed = false;
  f->read_corrupt_armed = false;
  f->erase_partial_armed = false;
}

void flash_inject_io_error(flash_t *f, flash_op_t op, int page, int offset, int count) {
  f->fail_op = (int)op;
  f->fail_page = page;
  f->fail_offset = offset;
  f->fail_skip = 0;
  f->fail_count = count;
}

void flash_inject_io_error_after(flash_t *f, flash_op_t op, int page, int offset, int skip, int count) {
  f->fail_op = (int)op;
  f->fail_page = page;
  f->fail_offset = offset;
  f->fail_skip = skip;
  f->fail_count = count;
}

void flash_inject_program_result(flash_t *f, int page, int offset, uint16_t observed) {
  f->program_partial_armed = true;
  f->program_partial_page = page;
  f->program_partial_offset = offset;
  f->program_partial_observed = observed;
}

void flash_inject_program_lie(flash_t *f, int page, int offset, uint16_t stored) {
  f->program_lie_armed = true;
  f->program_lie_page = page;
  f->program_lie_offset = offset;
  f->program_lie_stored = stored;
}

void flash_inject_read_corruption(flash_t *f, int page, int offset, int skip, int count, uint8_t xor_mask) {
  f->read_corrupt_armed = true;
  f->read_corrupt_page = page;
  f->read_corrupt_offset = offset;
  f->read_corrupt_skip = skip;
  f->read_corrupt_count = count;
  f->read_corrupt_xor = xor_mask;
}

void flash_inject_erase_mask(flash_t *f, int page, const uint8_t mask[FLASH_PAGE_SIZE]) {
  f->erase_partial_armed = true;
  f->erase_partial_page = page;
  memcpy(f->erase_partial_mask, mask, FLASH_PAGE_SIZE);
}
