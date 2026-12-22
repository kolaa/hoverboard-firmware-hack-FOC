#include "config_inspector.h"

#include <string.h>

static int read_checked(config_read_word_fn read, void *ctx, uint32_t base, uint32_t offset,
                        uint16_t *value) {
  if (!read || !value) return -1;
  if (base != CONFIG_INSPECTOR_PAGE0_ADDR && base != CONFIG_INSPECTOR_PAGE1_ADDR) return -1;
  if ((offset & 1u) != 0 || offset + 2u > CONFIG_INSPECTOR_PAGE_BYTES) return -1;
  return read(ctx, base + offset, value);
}

static int find_allowed(const uint16_t *allowed, uint8_t count, uint16_t virt) {
  for (uint8_t i = 0; i < count; i++) {
    if (allowed[i] == virt) return (int)i;
  }
  return -1;
}

static void clear_values(config_value_t *values, const uint16_t *allowed, uint8_t count) {
  for (uint8_t i = 0; i < CONFIG_INSPECTOR_MAX_VARS; i++) {
    values[i].virt = (i < count) ? allowed[i] : 0u;
    values[i].value = 0u;
    values[i].found = 0u;
  }
}

static void classify_page(config_read_word_fn read, void *ctx, uint32_t base,
                          const uint16_t *allowed, uint8_t count,
                          config_page_info_t *info, config_value_t *values) {
  uint16_t header = 0;
  uint16_t padding = 0;
  info->state = CONFIG_PAGE_READ_ERROR;
  info->occupied_slots = 0;

  if (read_checked(read, ctx, base, 0u, &header) != 0) return;

  if (header == CONFIG_LEGACY_VALID) {
    config_page_state_t first_bad = CONFIG_PAGE_VALID;
    uint16_t occupied = 0;
    int empty_seen = 0;

    if (read_checked(read, ctx, base, 2u, &padding) != 0) return;
    if (padding != CONFIG_LEGACY_ERASED) first_bad = CONFIG_PAGE_DIRTY_TAIL;

    for (uint32_t slot = 0; slot < CONFIG_INSPECTOR_MAX_SLOTS; slot++) {
      uint32_t off = 4u + slot * 4u;
      uint16_t data = 0;
      uint16_t virt = 0;
      if (read_checked(read, ctx, base, off, &data) != 0) return;
      if (read_checked(read, ctx, base, off + 2u, &virt) != 0) return;

      if (data == CONFIG_LEGACY_ERASED && virt == CONFIG_LEGACY_ERASED) {
        empty_seen = 1;
        continue;
      }
      if (empty_seen) {
        if (first_bad == CONFIG_PAGE_VALID) first_bad = CONFIG_PAGE_DIRTY_TAIL;
        continue;
      }
      if (virt == CONFIG_LEGACY_ERASED) {
        /* Data was programmed but the virtual address was not: interrupted
         * write in the old data -> virtual address slot order. */
        if (first_bad == CONFIG_PAGE_VALID) first_bad = CONFIG_PAGE_PARTIAL_SLOT;
        continue;
      }
      int idx = find_allowed(allowed, count, virt);
      if (idx < 0) {
        if (first_bad == CONFIG_PAGE_VALID) first_bad = CONFIG_PAGE_ADDRESS_CONFLICT;
        continue;
      }
      occupied++;
      values[idx].value = data;
      values[idx].found = 1u;
    }
    info->occupied_slots = occupied;
    info->state = first_bad;
    return;
  }

  if (header == CONFIG_LEGACY_ERASED) {
    int incomplete = 0;
    for (uint32_t off = 2u; off < CONFIG_INSPECTOR_PAGE_BYTES; off += 2u) {
      uint16_t v = 0;
      if (read_checked(read, ctx, base, off, &v) != 0) return;
      if (v != CONFIG_LEGACY_ERASED) incomplete = 1;
    }
    info->state = incomplete ? CONFIG_PAGE_INCOMPLETE_ERASE : CONFIG_PAGE_ERASED;
    return;
  }

  if (header == CONFIG_LEGACY_RECEIVE) {
    for (uint32_t off = 2u; off < CONFIG_INSPECTOR_PAGE_BYTES; off += 2u) {
      uint16_t v = 0;
      if (read_checked(read, ctx, base, off, &v) != 0) return;
    }
    info->state = CONFIG_PAGE_RECEIVE;
    return;
  }

  /* Unknown header: still read the whole page so a read error is not hidden. */
  for (uint32_t off = 2u; off < CONFIG_INSPECTOR_PAGE_BYTES; off += 2u) {
    uint16_t v = 0;
    if (read_checked(read, ctx, base, off, &v) != 0) return;
  }
  info->state = CONFIG_PAGE_UNKNOWN_HEADER;
}

config_inspection_status_t config_store_inspect(config_read_word_fn read, void *ctx,
                                                const uint16_t *allowed_virt, uint8_t allowed_count,
                                                config_inspection_t *out) {
  if (!out) return CONFIG_INSPECT_AMBIGUOUS;
  memset(out, 0, sizeof(*out));
  out->valid_page = -1;
  if (!read || allowed_count > CONFIG_INSPECTOR_MAX_VARS ||
      (allowed_count > 0 && !allowed_virt)) {
    out->pages[0].state = CONFIG_PAGE_READ_ERROR;
    out->pages[1].state = CONFIG_PAGE_READ_ERROR;
    out->status = CONFIG_INSPECT_AMBIGUOUS;
    return out->status;
  }

  config_value_t values0[CONFIG_INSPECTOR_MAX_VARS];
  config_value_t values1[CONFIG_INSPECTOR_MAX_VARS];
  clear_values(values0, allowed_virt, allowed_count);
  clear_values(values1, allowed_virt, allowed_count);

  /* Both pages are always classified before any decision is made. */
  classify_page(read, ctx, CONFIG_INSPECTOR_PAGE0_ADDR, allowed_virt, allowed_count,
                &out->pages[0], values0);
  classify_page(read, ctx, CONFIG_INSPECTOR_PAGE1_ADDR, allowed_virt, allowed_count,
                &out->pages[1], values1);

  int valid0 = (out->pages[0].state == CONFIG_PAGE_VALID);
  int valid1 = (out->pages[1].state == CONFIG_PAGE_VALID);
  int erased0 = (out->pages[0].state == CONFIG_PAGE_ERASED);
  int erased1 = (out->pages[1].state == CONFIG_PAGE_ERASED);

  if (erased0 && erased1) {
    out->status = CONFIG_INSPECT_EMPTY;
    return out->status;
  }
  if (valid0 && erased1) {
    out->status = CONFIG_INSPECT_LEGACY_CANDIDATE;
    out->valid_page = 0;
    out->value_count = allowed_count;
    memcpy(out->values, values0, sizeof(values0));
    return out->status;
  }
  if (erased0 && valid1) {
    out->status = CONFIG_INSPECT_LEGACY_CANDIDATE;
    out->valid_page = 1;
    out->value_count = allowed_count;
    memcpy(out->values, values1, sizeof(values1));
    return out->status;
  }

  /* Two VALID pages, RECEIVE, incomplete erase, dirty tail, partial slot,
   * address conflict, unknown header or a read error: never choose. */
  out->status = CONFIG_INSPECT_AMBIGUOUS;
  return out->status;
}

int config_store_lookup(const config_inspection_t *insp, uint16_t virt, uint16_t *value) {
  if (!insp || !value) return 0;
  for (uint8_t i = 0; i < insp->value_count && i < CONFIG_INSPECTOR_MAX_VARS; i++) {
    if (insp->values[i].found && insp->values[i].virt == virt) {
      *value = insp->values[i].value;
      return 1;
    }
  }
  return 0;
}
