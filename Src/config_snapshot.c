#include "config_snapshot.h"

#include <string.h>

static uint16_t get16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int all_ff(const uint8_t *p, size_t n) {
  for (size_t i = 0; i < n; i++) {
    if (p[i] != 0xFFu) return 0;
  }
  return 1;
}

uint32_t config_snapshot_crc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return ~crc;
}

uint16_t config_snapshot_payload_len(uint8_t schema_id, uint8_t input_count) {
  if (schema_id != CONFIG_SNAPSHOT_SCHEMA_USART) return 0u;
  if (input_count == 0u || input_count > CONFIG_SNAPSHOT_MAX_INPUTS) return 0u;
  return (uint16_t)(10u + 14u * input_count);
}

static int binding_equal(const config_binding_t *a, const config_binding_t *b) {
  if (a->profile_id != b->profile_id || a->board_variant != b->board_variant ||
      a->variant_code != b->variant_code || a->schema_id != b->schema_id) return 0;
  return memcmp(a->uid, b->uid, sizeof(a->uid)) == 0;
}

static int input_order_ok(uint8_t type, int16_t min, int16_t mid, int16_t max,
                          int16_t range_min, int16_t range_max) {
  if (range_min >= range_max) return 0;
  if (min < range_min || min > range_max) return 0;
  if (max < range_min || max > range_max) return 0;
  if (min >= max) return 0;
  if (type == 2u) {
    if (mid < range_min || mid > range_max) return 0;
    if (!(min < mid && mid < max)) return 0;
  }
  return 1;
}

int config_snapshot_validate(const config_logical_t *logical, const config_binding_t *binding,
                             const config_snapshot_rules_t *rules) {
  if (!logical || !binding || !rules) return 0;
  if (!binding_equal(binding, &rules->binding)) return 0;
  if (logical->generation == 0u) return 0;
  if (logical->schema_id != CONFIG_SNAPSHOT_SCHEMA_USART ||
      binding->schema_id != CONFIG_SNAPSHOT_SCHEMA_USART) return 0;
  if (rules->input_count == 0u || rules->input_count > CONFIG_SNAPSHOT_MAX_INPUTS) return 0;
  if (logical->input_count != rules->input_count) return 0;
  if (rules->i_max_limit <= 0 || rules->n_max_limit <= 0) return 0;
  if (logical->i_max_left <= 0 || logical->i_max_left > rules->i_max_limit) return 0;
  if (logical->i_max_right <= 0 || logical->i_max_right > rules->i_max_limit) return 0;
  if (logical->n_max_left <= 0 || logical->n_max_left > rules->n_max_limit) return 0;
  if (logical->n_max_right <= 0 || logical->n_max_right > rules->n_max_limit) return 0;
  for (uint8_t i = 0; i < logical->input_count; i++) {
    for (int ch = 0; ch < 2; ch++) {
      if (logical->input_typ[i][ch] > 3u) return 0;
      if (!input_order_ok(logical->input_typ[i][ch],
                          logical->input_min[i][ch], logical->input_mid[i][ch],
                          logical->input_max[i][ch],
                          rules->input_min[i], rules->input_max[i])) return 0;
    }
  }
  return 1;
}

static int decode_payload(const uint8_t *payload, uint16_t payload_len, uint16_t schema_id,
                          config_logical_t *logical) {
  memset(logical, 0, sizeof(*logical));
  logical->schema_id = (uint8_t)schema_id;
  if (schema_id != CONFIG_SNAPSHOT_SCHEMA_USART) return 0;
  if (payload_len != 24u && payload_len != 38u) return 0;
  logical->i_max_left = (int16_t)get16(payload + 0u);
  logical->i_max_right = (int16_t)get16(payload + 2u);
  logical->n_max_left = (int16_t)get16(payload + 4u);
  logical->n_max_right = (int16_t)get16(payload + 6u);
  logical->input_count = payload[8];
  if (payload[9] != 0u) return 0;
  if (config_snapshot_payload_len(schema_id, logical->input_count) != payload_len) return 0;
  for (uint8_t i = 0; i < logical->input_count; i++) {
    const uint8_t *p = payload + 10u + 14u * i;
    logical->input_typ[i][0] = p[0];
    logical->input_typ[i][1] = p[1];
    logical->input_min[i][0] = (int16_t)get16(p + 2u);
    logical->input_mid[i][0] = (int16_t)get16(p + 4u);
    logical->input_max[i][0] = (int16_t)get16(p + 6u);
    logical->input_min[i][1] = (int16_t)get16(p + 8u);
    logical->input_mid[i][1] = (int16_t)get16(p + 10u);
    logical->input_max[i][1] = (int16_t)get16(p + 12u);
  }
  return 1;
}

static int header_tail_erased(const uint8_t page[CONFIG_SNAPSHOT_PAGE_BYTES]) {
  for (uint16_t k = 2u; k <= 46u; k += 2u) {
    int tail_ff = 1;
    for (uint16_t i = k; i < CONFIG_SNAPSHOT_HEADER_SIZE; i++) {
      if (page[i] != 0xFFu) { tail_ff = 0; break; }
    }
    if (tail_ff) return 1;
  }
  return 0;
}

void config_snapshot_inspect_page(const uint8_t page[CONFIG_SNAPSHOT_PAGE_BYTES],
                                  const config_snapshot_rules_t *rules,
                                  config_snapshot_page_t *out) {
  if (!out) return;
  memset(out, 0, sizeof(*out));
  out->state = CONFIG_SNAP_PAGE_CORRUPT;
  out->error = CONFIG_SNAP_ERR_MAGIC;
  if (!page || !rules) return;

  if (all_ff(page, CONFIG_SNAPSHOT_PAGE_BYTES)) {
    out->state = CONFIG_SNAP_PAGE_ERASED;
    out->error = CONFIG_SNAP_OK;
    return;
  }
  if (get16(page + 0u) != (uint16_t)CONFIG_SNAPSHOT_MAGIC) return;
  if (page[2] != 0x47u || page[3] != 0x34u) {
    out->state = (page[2] == 0xFFu && page[3] == 0xFFu) ? CONFIG_SNAP_PAGE_INCOMPLETE
                                                         : CONFIG_SNAP_PAGE_CORRUPT;
    out->error = CONFIG_SNAP_ERR_MAGIC;
    return;
  }

  uint16_t version = get16(page + 4u);
  uint16_t total_len = get16(page + 6u);
  uint16_t profile_id = get16(page + 8u);
  uint16_t board_variant = get16(page + 10u);
  uint16_t variant_code = get16(page + 12u);
  uint16_t schema_id = get16(page + 14u);
  uint32_t generation = get32(page + 16u);
  uint16_t payload_len = get16(page + 32u);
  uint16_t reserved0 = get16(page + 34u);
  uint32_t payload_crc = get32(page + 36u);
  uint32_t reserved1 = get32(page + 40u);
  uint32_t header_crc = get32(page + 44u);

  if (version != CONFIG_SNAPSHOT_VERSION || reserved0 != 0u || reserved1 != 0u ||
      header_crc != config_snapshot_crc32(page, 44u)) {
    out->state = header_tail_erased(page) ? CONFIG_SNAP_PAGE_INCOMPLETE : CONFIG_SNAP_PAGE_CORRUPT;
    out->error = CONFIG_SNAP_ERR_HEADER;
    return;
  }

  if (schema_id != CONFIG_SNAPSHOT_SCHEMA_USART ||
      payload_len > CONFIG_SNAPSHOT_MAX_PAYLOAD ||
      (payload_len != 24u && payload_len != 38u) ||
      total_len != (uint16_t)(CONFIG_SNAPSHOT_HEADER_SIZE + payload_len + 2u) ||
      total_len > CONFIG_SNAPSHOT_PAGE_BYTES) {
    out->error = CONFIG_SNAP_ERR_LENGTH;
    return;
  }

  config_binding_t header_binding;
  header_binding.profile_id = profile_id;
  header_binding.board_variant = board_variant;
  header_binding.variant_code = variant_code;
  header_binding.schema_id = schema_id;
  memcpy(header_binding.uid, page + 20u, sizeof(header_binding.uid));
  if (!binding_equal(&header_binding, &rules->binding)) {
    out->error = CONFIG_SNAP_ERR_BINDING;
    return;
  }

  if (!all_ff(page + total_len, (size_t)CONFIG_SNAPSHOT_PAGE_BYTES - total_len)) {
    out->error = CONFIG_SNAP_ERR_LENGTH;
    return;
  }

  uint16_t commit_offset = (uint16_t)(CONFIG_SNAPSHOT_HEADER_SIZE + payload_len);
  uint16_t commit = get16(page + commit_offset);
  out->generation = generation;
  out->total_len = total_len;
  out->commit_offset = commit_offset;
  if (commit != CONFIG_SNAPSHOT_COMMIT) {
    out->state = CONFIG_SNAP_PAGE_INCOMPLETE;
    out->error = CONFIG_SNAP_ERR_COMMIT;
    return;
  }
  if (config_snapshot_crc32(page + CONFIG_SNAPSHOT_HEADER_SIZE, payload_len) != payload_crc) {
    out->error = CONFIG_SNAP_ERR_CRC;
    return;
  }
  config_logical_t logical;
  if (!decode_payload(page + CONFIG_SNAPSHOT_HEADER_SIZE, payload_len, schema_id, &logical)) {
    out->error = CONFIG_SNAP_ERR_PAYLOAD;
    return;
  }
  logical.generation = generation;
  if (!config_snapshot_validate(&logical, &rules->binding, rules)) {
    out->error = CONFIG_SNAP_ERR_PAYLOAD;
    return;
  }
  out->state = CONFIG_SNAP_PAGE_VALID;
  out->error = CONFIG_SNAP_OK;
  out->logical = logical;
}

config_selection_status_t config_snapshot_select(const config_snapshot_page_t pages[2],
                                                 const config_snapshot_rules_t *rules,
                                                 config_selection_t *out) {
  if (!pages || !out || !rules) return CONFIG_SELECT_INVALID;
  memset(out, 0, sizeof(*out));
  out->pages[0] = pages[0];
  out->pages[1] = pages[1];
  out->active_page = -1;
  if (pages[0].state == CONFIG_SNAP_PAGE_CORRUPT || pages[1].state == CONFIG_SNAP_PAGE_CORRUPT) {
    out->status = CONFIG_SELECT_INVALID;
    return out->status;
  }
  int v0 = pages[0].state == CONFIG_SNAP_PAGE_VALID;
  int v1 = pages[1].state == CONFIG_SNAP_PAGE_VALID;
  int e0 = pages[0].state == CONFIG_SNAP_PAGE_ERASED;
  int e1 = pages[1].state == CONFIG_SNAP_PAGE_ERASED;
  if (e0 && e1) {
    out->status = CONFIG_SELECT_EMPTY;
    return out->status;
  }
  if (v0 && v1) {
    uint32_t g0 = pages[0].generation, g1 = pages[1].generation;
    uint32_t diff = (g0 > g1) ? (g0 - g1) : (g1 - g0);
    if (diff != 1u) {
      out->status = CONFIG_SELECT_INVALID;
      return out->status;
    }
    out->active_page = (g0 > g1) ? 0 : 1;
    out->active = pages[out->active_page].logical;
    out->status = CONFIG_SELECT_VALID;
    return out->status;
  }
  if (v0 || v1) {
    int valid = v0 ? 0 : 1;
    int other = 1 - valid;
    out->active_page = (int8_t)valid;
    out->active = pages[valid].logical;
    if (pages[other].state == CONFIG_SNAP_PAGE_ERASED) {
      out->status = CONFIG_SELECT_VALID;
    } else if (pages[other].state == CONFIG_SNAP_PAGE_INCOMPLETE) {
      out->status = CONFIG_SELECT_INTERRUPTED;
    } else {
      out->status = CONFIG_SELECT_INVALID;
    }
    return out->status;
  }
  out->status = CONFIG_SELECT_INVALID;
  return out->status;
}
