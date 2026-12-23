#include "config_snapshot.h"

#include <string.h>

static uint16_t get16(const uint8_t *p) {
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t get32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
         ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)(v >> 8);
}

static void put32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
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
  if (schema_id == CONFIG_SNAPSHOT_SCHEMA_USART) {
    if (input_count == 0u || input_count > CONFIG_SNAPSHOT_MAX_INPUTS) return 0u;
    return (uint16_t)(10u + 14u * input_count);
  }
  if (schema_id == CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER) {
    return (input_count == 0u) ? 2u : 0u;
  }
  return 0u;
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
  if (logical->schema_id != binding->schema_id) return 0;

  if (binding->schema_id == CONFIG_SNAPSHOT_SCHEMA_USART) {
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

  if (binding->schema_id == CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER) {
    if (logical->input_count != 0u) return 0;
    uint32_t cm = (uint32_t)logical->transpotter_distance_mm / 10u;
    if (cm < rules->transpotter_min_cm || cm > rules->transpotter_max_cm) return 0;
    return 1;
  }
  return 0;
}

static uint16_t encode_payload(const config_logical_t *logical, uint8_t *payload) {
  uint16_t len = config_snapshot_payload_len(logical->schema_id, logical->input_count);
  if (len == 0u) return 0u;
  memset(payload, 0, len);
  if (logical->schema_id == CONFIG_SNAPSHOT_SCHEMA_USART) {
    put16(payload + 0u, (uint16_t)logical->i_max_left);
    put16(payload + 2u, (uint16_t)logical->i_max_right);
    put16(payload + 4u, (uint16_t)logical->n_max_left);
    put16(payload + 6u, (uint16_t)logical->n_max_right);
    payload[8] = logical->input_count;
    payload[9] = 0u;
    for (uint8_t i = 0; i < logical->input_count; i++) {
      uint8_t *p = payload + 10u + 14u * i;
      p[0] = logical->input_typ[i][0];
      p[1] = logical->input_typ[i][1];
      put16(p + 2u, (uint16_t)logical->input_min[i][0]);
      put16(p + 4u, (uint16_t)logical->input_mid[i][0]);
      put16(p + 6u, (uint16_t)logical->input_max[i][0]);
      put16(p + 8u, (uint16_t)logical->input_min[i][1]);
      put16(p + 10u, (uint16_t)logical->input_mid[i][1]);
      put16(p + 12u, (uint16_t)logical->input_max[i][1]);
    }
  } else {
    put16(payload + 0u, logical->transpotter_distance_mm);
  }
  return len;
}

uint16_t config_snapshot_encode(const config_logical_t *logical, const config_binding_t *binding,
                                const config_snapshot_rules_t *rules, uint16_t commit,
                                uint8_t *page, size_t page_size) {
  if (!logical || !binding || !rules || !page || page_size < CONFIG_SNAPSHOT_PAGE_BYTES) return 0u;
  if (!config_snapshot_validate(logical, binding, rules)) return 0u;
  uint16_t payload_len = config_snapshot_payload_len(logical->schema_id, logical->input_count);
  if (payload_len == 0u) return 0u;
  uint16_t total_len = (uint16_t)(CONFIG_SNAPSHOT_HEADER_SIZE + payload_len + 2u);
  if (total_len > CONFIG_SNAPSHOT_PAGE_BYTES) return 0u;

  memset(page, 0xFF, CONFIG_SNAPSHOT_PAGE_BYTES);
  put32(page + 0u, CONFIG_SNAPSHOT_MAGIC);
  put16(page + 4u, CONFIG_SNAPSHOT_VERSION);
  put16(page + 6u, total_len);
  put16(page + 8u, binding->profile_id);
  put16(page + 10u, binding->board_variant);
  put16(page + 12u, binding->variant_code);
  put16(page + 14u, binding->schema_id);
  put32(page + 16u, logical->generation);
  memcpy(page + 20u, binding->uid, 12u);
  put16(page + 32u, payload_len);
  put16(page + 34u, 0u);
  put16(page + 36u, 0u);  /* payload CRC placeholder */
  put32(page + 40u, 0u);
  put32(page + 44u, 0u);  /* header CRC placeholder */

  uint8_t *payload = page + CONFIG_SNAPSHOT_HEADER_SIZE;
  if (encode_payload(logical, payload) != payload_len) return 0u;
  put32(page + 36u, config_snapshot_crc32(payload, payload_len));
  put32(page + 44u, config_snapshot_crc32(page, 44u));
  put16(page + CONFIG_SNAPSHOT_HEADER_SIZE + payload_len, commit);
  return total_len;
}

static int decode_payload(const uint8_t *payload, uint16_t payload_len, uint16_t schema_id,
                          config_logical_t *logical) {
  memset(logical, 0, sizeof(*logical));
  logical->schema_id = (uint8_t)schema_id;
  if (schema_id == CONFIG_SNAPSHOT_SCHEMA_USART) {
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
  if (schema_id == CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER) {
    if (payload_len != 2u) return 0;
    logical->input_count = 0u;
    logical->transpotter_distance_mm = get16(payload + 0u);
    return 1;
  }
  return 0;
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

  if (config_snapshot_payload_len((uint8_t)schema_id,
                                  (schema_id == CONFIG_SNAPSHOT_SCHEMA_USART) ? 1u : 0u) == 0u ||
      payload_len > CONFIG_SNAPSHOT_MAX_PAYLOAD ||
      total_len != (uint16_t)(CONFIG_SNAPSHOT_HEADER_SIZE + payload_len + 2u) ||
      total_len > CONFIG_SNAPSHOT_PAGE_BYTES) {
    out->error = CONFIG_SNAP_ERR_LENGTH;
    return;
  }
  if (schema_id == CONFIG_SNAPSHOT_SCHEMA_USART) {
    if (payload_len != 24u && payload_len != 38u) { out->error = CONFIG_SNAP_ERR_LENGTH; return; }
  } else if (payload_len != 2u) {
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

/* ---- Backend helpers ------------------------------------------------- */

static uint8_t work_pages[2][CONFIG_SNAPSHOT_PAGE_BYTES];
static uint8_t image_buf[CONFIG_SNAPSHOT_PAGE_BYTES];

static config_io_result_t read_page(const config_flash_backend_t *io, uint8_t page,
                                    uint8_t *buf) {
  if (!io || !io->read || page > 1u) return CONFIG_IO_ERROR;
  return io->read(io->ctx, page, 0u, buf, CONFIG_SNAPSHOT_PAGE_BYTES);
}

static int backend_common_ok(const config_flash_backend_t *io) {
  if (!io) return 0;
  return io->read && io->erase_page && io->unlock && io->lock && io->power_ok && io->now_ms;
}

static int backend_contract_ok(const config_flash_backend_t *io) {
  return backend_common_ok(io) && io->program16;
}

static int io_ready(const config_flash_backend_t *io, uint32_t deadline_ms) {
  if (!io || !io->power_ok || !io->now_ms) return 0;
  if (!io->power_ok(io->ctx)) return 0;
  if (deadline_ms != 0u && (int32_t)(io->now_ms(io->ctx) - deadline_ms) > 0) return 0;
  return 1;
}

static int permissions_ok(const config_save_permissions_t *perm) {
  if (!perm) return 0;
  return perm->explicit_command && perm->power_stable && perm->disarmed &&
         perm->hardware_inhibited && perm->control_stopped && perm->flash_exclusive;
}

static int logical_same_config(const config_logical_t *a, const config_logical_t *b) {
  if (a->schema_id != b->schema_id || a->input_count != b->input_count) return 0;
  if (a->i_max_left != b->i_max_left || a->i_max_right != b->i_max_right ||
      a->n_max_left != b->n_max_left || a->n_max_right != b->n_max_right) return 0;
  if (a->transpotter_distance_mm != b->transpotter_distance_mm) return 0;
  if (a->schema_id == CONFIG_SNAPSHOT_SCHEMA_USART) {
    for (uint8_t i = 0; i < a->input_count; i++) {
      for (int ch = 0; ch < 2; ch++) {
        if (a->input_typ[i][ch] != b->input_typ[i][ch] ||
            a->input_min[i][ch] != b->input_min[i][ch] ||
            a->input_mid[i][ch] != b->input_mid[i][ch] ||
            a->input_max[i][ch] != b->input_max[i][ch]) return 0;
      }
    }
  }
  return 1;
}

static config_save_result_t program_snapshot(const config_flash_backend_t *io,
                                             const config_save_permissions_t *perm,
                                             const config_logical_t *logical,
                                             const config_snapshot_rules_t *rules,
                                             uint8_t target_page, uint16_t commit_offset,
                                             int migration_mode,
                                             config_save_report_t *report) {
  if (!io_ready(io, perm->deadline_ms)) return CONFIG_SAVE_IO_ERROR;
  for (uint16_t off = 0u; off < commit_offset; off += 2u) {
    uint16_t value = get16(image_buf + off);
    if (value == 0xFFFFu) continue;
    if (!io_ready(io, perm->deadline_ms)) return CONFIG_SAVE_IO_ERROR;
    report->program_count++;
    if (io->program16(io->ctx, target_page, off, value) != CONFIG_IO_OK) {
      return CONFIG_SAVE_IO_ERROR;
    }
  }
  if (!io_ready(io, perm->deadline_ms)) return CONFIG_SAVE_IO_ERROR;
  if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  if (memcmp(work_pages[target_page], image_buf, commit_offset) != 0) return CONFIG_SAVE_IO_ERROR;
  if (!all_ff(work_pages[target_page] + commit_offset + 2u,
              CONFIG_SNAPSHOT_PAGE_BYTES - commit_offset - 2u)) return CONFIG_SAVE_IO_ERROR;

  if (!io_ready(io, perm->deadline_ms)) return CONFIG_SAVE_IO_ERROR;
  report->commit_attempted = 1u;
  report->program_count++;
  if (io->program16(io->ctx, target_page, commit_offset, CONFIG_SNAPSHOT_COMMIT) != CONFIG_IO_OK) {
    return CONFIG_SAVE_UNCERTAIN;
  }
  if (!io_ready(io, perm->deadline_ms)) return CONFIG_SAVE_UNCERTAIN;

  config_snapshot_page_t pages[2];
  for (uint8_t p = 0u; p < 2u; p++) {
    if (read_page(io, p, work_pages[p]) != CONFIG_IO_OK) return CONFIG_SAVE_UNCERTAIN;
    config_snapshot_inspect_page(work_pages[p], rules, &pages[p]);
  }
  if (pages[target_page].state != CONFIG_SNAP_PAGE_VALID ||
      pages[target_page].generation != logical->generation ||
      !logical_same_config(&pages[target_page].logical, logical)) {
    return CONFIG_SAVE_UNCERTAIN;
  }
  if (!migration_mode) {
    config_selection_t sel;
    if (config_snapshot_select(pages, rules, &sel) != CONFIG_SELECT_VALID ||
        sel.active_page != (int8_t)target_page ||
        sel.active.generation != logical->generation) {
      return CONFIG_SAVE_UNCERTAIN;
    }
  }
  report->committed = 1u;
  return CONFIG_SAVE_OK;
}

config_save_result_t config_snapshot_save(const config_flash_backend_t *io,
                                          const config_snapshot_rules_t *rules,
                                          const config_logical_t *logical,
                                          const config_save_permissions_t *perm,
                                          config_save_report_t *report) {
  if (report) memset(report, 0, sizeof(*report));
  if (report) { report->target_page = 0xFFu; report->source_page = 0xFFu; }
  if (!io || !rules || !logical || !perm || !report) return CONFIG_SAVE_REFUSED;
  if (!permissions_ok(perm) || !perm->power_stable) return CONFIG_SAVE_REFUSED;
  if (!backend_contract_ok(io)) return CONFIG_SAVE_REFUSED;

  config_snapshot_page_t pages[2];
  for (uint8_t p = 0u; p < 2u; p++) {
    if (read_page(io, p, work_pages[p]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
    config_snapshot_inspect_page(work_pages[p], rules, &pages[p]);
  }
  config_selection_t sel;
  config_selection_status_t st = config_snapshot_select(pages, rules, &sel);
  uint8_t target_page;
  uint8_t source_page = 0xFFu;
  uint32_t new_generation;

  if (st == CONFIG_SELECT_VALID) {
    source_page = (uint8_t)sel.active_page;
    target_page = (uint8_t)(1 - source_page);
    if (pages[target_page].state != CONFIG_SNAP_PAGE_ERASED &&
        pages[target_page].state != CONFIG_SNAP_PAGE_VALID) return CONFIG_SAVE_REFUSED;
    if (logical_same_config(&sel.active, logical)) {
      report->result = CONFIG_SAVE_NO_CHANGE;
      report->source_page = source_page;
      report->target_page = target_page;
      report->generation = sel.active.generation;
      return CONFIG_SAVE_NO_CHANGE;
    }
    if (sel.active.generation >= 0xFFFFFFFFu) return CONFIG_SAVE_REFUSED;
    new_generation = sel.active.generation + 1u;
  } else if (st == CONFIG_SELECT_EMPTY) {
    if (!perm->service_mode) return CONFIG_SAVE_REFUSED;
    source_page = 0xFFu;
    target_page = 0u;
    new_generation = 1u;
  } else {
    return CONFIG_SAVE_REFUSED;
  }

  config_logical_t newlogical = *logical;
  newlogical.generation = new_generation;
  newlogical.schema_id = rules->binding.schema_id;
  if (!config_snapshot_validate(&newlogical, &rules->binding, rules)) return CONFIG_SAVE_REFUSED;
  uint16_t total_len = config_snapshot_encode(&newlogical, &rules->binding, rules,
                                              CONFIG_SNAPSHOT_COMMIT,
                                              image_buf, sizeof(image_buf));
  if (total_len == 0u) return CONFIG_SAVE_REFUSED;
  uint16_t commit_offset = (uint16_t)(total_len - 2u);

  /* Recheck the active page immediately before touching the other page. */
  if (source_page != 0xFFu) {
    if (read_page(io, source_page, work_pages[source_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
    config_snapshot_page_t recheck;
    config_snapshot_inspect_page(work_pages[source_page], rules, &recheck);
    if (recheck.state != CONFIG_SNAP_PAGE_VALID ||
        recheck.generation != sel.active.generation ||
        !logical_same_config(&recheck.logical, &sel.active)) {
      return CONFIG_SAVE_REFUSED;
    }
  }
  if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  int target_erased = all_ff(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  if (!target_erased && source_page == 0xFFu) return CONFIG_SAVE_REFUSED;
  if (!io_ready(io, perm->deadline_ms)) return CONFIG_SAVE_IO_ERROR;
  if (io->unlock(io->ctx) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;

  config_save_result_t result = CONFIG_SAVE_OK;
  if (!target_erased) {
    if (!io_ready(io, perm->deadline_ms)) {
      result = CONFIG_SAVE_IO_ERROR;
      goto done;
    }
    report->erase_count++;
    if (io->erase_page(io->ctx, target_page) != CONFIG_IO_OK) {
      result = CONFIG_SAVE_IO_ERROR;
      goto done;
    }
    if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK ||
        !all_ff(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES)) {
      result = CONFIG_SAVE_IO_ERROR;
      goto done;
    }
  }

  report->source_page = source_page;
  report->target_page = target_page;
  report->generation = new_generation;
  result = program_snapshot(io, perm, &newlogical, rules, target_page, commit_offset, 0, report);
done:
  if (io->lock) io->lock(io->ctx);
  report->result = result;
  return result;
}

static config_save_result_t write_migration_snapshot(const config_flash_backend_t *io,
                                                     const config_save_permissions_t *perm,
                                                     const config_snapshot_rules_t *rules,
                                                     const config_logical_t *logical,
                                                     uint8_t target_page,
                                                     config_save_report_t *report) {
  if (!config_snapshot_validate(logical, &rules->binding, rules)) return CONFIG_SAVE_REFUSED;
  uint16_t total_len = config_snapshot_encode(logical, &rules->binding, rules,
                                              CONFIG_SNAPSHOT_COMMIT,
                                              image_buf, sizeof(image_buf));
  if (total_len == 0u) return CONFIG_SAVE_REFUSED;
  if (!io_ready(io, perm->deadline_ms)) return CONFIG_SAVE_IO_ERROR;
  if (io->unlock(io->ctx) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  config_save_result_t result = program_snapshot(io, perm, logical, rules, target_page,
                                                 (uint16_t)(total_len - 2u), 1, report);
  if (io->lock) io->lock(io->ctx);
  report->result = result;
  return result;
}

static int new_format_like(const uint8_t *page, const config_snapshot_page_t *p) {
  if (p->state == CONFIG_SNAP_PAGE_VALID || p->state == CONFIG_SNAP_PAGE_INCOMPLETE) return 1;
  if (p->state == CONFIG_SNAP_PAGE_CORRUPT && p->error != CONFIG_SNAP_ERR_MAGIC) return 1;
  uint16_t header = (uint16_t)(page[0] | ((uint16_t)page[1] << 8));
  return header == (uint16_t)CONFIG_SNAPSHOT_MAGIC;
}

config_save_result_t config_snapshot_migrate_legacy(const config_flash_backend_t *io,
                                                    const config_snapshot_rules_t *rules,
                                                    const config_logical_t *logical,
                                                    const config_save_permissions_t *perm,
                                                    uint8_t source_page, uint8_t target_page,
                                                    config_migration_report_t *report) {
  if (report) memset(report, 0, sizeof(*report));
  if (report) { report->source_page = source_page; report->target_page = target_page; }
  if (!io || !rules || !logical || !perm || !report) return CONFIG_SAVE_REFUSED;
  if (!permissions_ok(perm) || !perm->service_mode || source_page > 1u || target_page > 1u ||
      source_page == target_page) return CONFIG_SAVE_REFUSED;
  if (!backend_contract_ok(io)) return CONFIG_SAVE_REFUSED;

  if (read_page(io, source_page, work_pages[source_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  report->source_hash = config_snapshot_crc32(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  report->target_hash = config_snapshot_crc32(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  if (all_ff(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES)) return CONFIG_SAVE_REFUSED;
  if (!all_ff(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES)) return CONFIG_SAVE_REFUSED;
  config_snapshot_page_t src_new;
  config_snapshot_inspect_page(work_pages[source_page], rules, &src_new);
  /* The source must be legacy, not a new-format page (even a damaged one). */
  if (new_format_like(work_pages[source_page], &src_new)) return CONFIG_SAVE_REFUSED;

  config_logical_t newlogical = *logical;
  newlogical.generation = 1u;
  newlogical.schema_id = rules->binding.schema_id;
  config_save_report_t save_report;
  config_save_result_t r = write_migration_snapshot(io, perm, rules, &newlogical,
                                                    target_page, &save_report);
  report->result = r;
  report->generation = 1u;
  report->source_preserved = 1u;
  if (r == CONFIG_SAVE_OK) {
    config_snapshot_page_t dst_new;
    config_snapshot_inspect_page(work_pages[target_page], rules, &dst_new);
    report->target_valid = (dst_new.state == CONFIG_SNAP_PAGE_VALID) ? 1u : 0u;
    report->target_hash = config_snapshot_crc32(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  }
  if (read_page(io, source_page, work_pages[source_page]) != CONFIG_IO_OK ||
      config_snapshot_crc32(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES) != report->source_hash) {
    report->source_preserved = 0u;
    report->result = CONFIG_SAVE_UNCERTAIN;
    return CONFIG_SAVE_UNCERTAIN;
  }
  return r;
}

config_save_result_t config_snapshot_migration_complete(const config_flash_backend_t *io,
                                                        const config_snapshot_rules_t *rules,
                                                        const config_save_permissions_t *perm,
                                                        uint8_t source_page, uint8_t target_page,
                                                        uint32_t expected_source_hash,
                                                        config_migration_report_t *report) {
  if (report) memset(report, 0, sizeof(*report));
  if (report) { report->source_page = source_page; report->target_page = target_page; }
  if (!io || !rules || !perm || !report || source_page > 1u || target_page > 1u ||
      source_page == target_page) return CONFIG_SAVE_REFUSED;
  if (!permissions_ok(perm) || !perm->service_mode) return CONFIG_SAVE_REFUSED;
  if (!backend_common_ok(io)) return CONFIG_SAVE_REFUSED;

  if (read_page(io, source_page, work_pages[source_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  uint32_t source_hash = config_snapshot_crc32(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  uint32_t target_hash = config_snapshot_crc32(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  report->source_hash = source_hash;
  report->target_hash = target_hash;
  report->source_preserved = 1u;
  if (source_hash != expected_source_hash) return CONFIG_SAVE_REFUSED;
  config_snapshot_page_t target;
  config_snapshot_inspect_page(work_pages[target_page], rules, &target);
  if (target.state != CONFIG_SNAP_PAGE_VALID) return CONFIG_SAVE_REFUSED;
  report->target_valid = 1u;
  report->generation = target.generation;
  if (!io_ready(io, 0u)) return CONFIG_SAVE_IO_ERROR;
  if (io->unlock(io->ctx) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  config_save_result_t result = CONFIG_SAVE_OK;
  if (io->erase_page(io->ctx, source_page) != CONFIG_IO_OK) {
    result = CONFIG_SAVE_IO_ERROR;
    goto refresh;
  }
  if (read_page(io, source_page, work_pages[source_page]) != CONFIG_IO_OK ||
      !all_ff(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES)) {
    result = CONFIG_SAVE_UNCERTAIN;
    report->source_preserved = 0u;
    goto refresh;
  }
  report->source_preserved = 0u;
  if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK) {
    result = CONFIG_SAVE_UNCERTAIN;
    report->target_valid = 0u;
    goto done;
  }
  config_snapshot_inspect_page(work_pages[target_page], rules, &target);
  if (target.state != CONFIG_SNAP_PAGE_VALID ||
      config_snapshot_crc32(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES) != target_hash) {
    result = CONFIG_SAVE_UNCERTAIN;
    report->target_valid = 0u;
  }
  goto done;
refresh:
  /* Re-read both pages so the report reflects partial erases truthfully. */
  if (read_page(io, source_page, work_pages[source_page]) == CONFIG_IO_OK) {
    report->source_hash = config_snapshot_crc32(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES);
    report->source_preserved = (report->source_hash == expected_source_hash) ? 1u : 0u;
    if (!report->source_preserved) result = CONFIG_SAVE_UNCERTAIN;
  } else {
    report->source_preserved = 0u;
    result = CONFIG_SAVE_UNCERTAIN;
  }
  if (read_page(io, target_page, work_pages[target_page]) == CONFIG_IO_OK) {
    config_snapshot_page_t after;
    config_snapshot_inspect_page(work_pages[target_page], rules, &after);
    report->target_hash = config_snapshot_crc32(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES);
    report->target_valid = (after.state == CONFIG_SNAP_PAGE_VALID &&
                            report->target_hash == target_hash) ? 1u : 0u;
  } else {
    report->target_valid = 0u;
    result = CONFIG_SAVE_UNCERTAIN;
  }
done:
  io->lock(io->ctx);
  report->result = result;
  return result;
}

config_save_result_t config_snapshot_migration_rollback(const config_flash_backend_t *io,
                                                        const config_snapshot_rules_t *rules,
                                                        const config_save_permissions_t *perm,
                                                        uint8_t source_page, uint8_t target_page,
                                                        uint32_t expected_source_hash,
                                                        config_migration_report_t *report) {
  if (report) memset(report, 0, sizeof(*report));
  if (report) { report->source_page = source_page; report->target_page = target_page; }
  if (!io || !rules || !perm || !report || source_page > 1u || target_page > 1u ||
      source_page == target_page) return CONFIG_SAVE_REFUSED;
  if (!permissions_ok(perm) || !perm->service_mode) return CONFIG_SAVE_REFUSED;
  if (!backend_common_ok(io)) return CONFIG_SAVE_REFUSED;

  if (read_page(io, source_page, work_pages[source_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  uint32_t source_hash = config_snapshot_crc32(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  report->source_hash = source_hash;
  report->target_hash = config_snapshot_crc32(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES);
  report->source_preserved = 1u;
  if (source_hash != expected_source_hash) return CONFIG_SAVE_REFUSED;
  config_snapshot_page_t target;
  config_snapshot_inspect_page(work_pages[target_page], rules, &target);
  if (target.state != CONFIG_SNAP_PAGE_VALID) return CONFIG_SAVE_REFUSED;
  report->target_valid = 1u;
  report->generation = target.generation;
  if (!io_ready(io, 0u)) return CONFIG_SAVE_IO_ERROR;
  if (io->unlock(io->ctx) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  config_save_result_t result = CONFIG_SAVE_OK;
  if (io->erase_page(io->ctx, target_page) != CONFIG_IO_OK) {
    result = CONFIG_SAVE_IO_ERROR;
    goto refresh;
  }
  if (read_page(io, target_page, work_pages[target_page]) != CONFIG_IO_OK ||
      !all_ff(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES)) {
    result = CONFIG_SAVE_UNCERTAIN;
    report->target_valid = 0u;
    goto refresh;
  }
  report->target_valid = 0u;
  if (read_page(io, source_page, work_pages[source_page]) != CONFIG_IO_OK ||
      config_snapshot_crc32(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES) != source_hash) {
    result = CONFIG_SAVE_UNCERTAIN;
    report->source_preserved = 0u;
  }
  goto done;
refresh:
  if (read_page(io, target_page, work_pages[target_page]) == CONFIG_IO_OK) {
    config_snapshot_page_t after;
    config_snapshot_inspect_page(work_pages[target_page], rules, &after);
    report->target_hash = config_snapshot_crc32(work_pages[target_page], CONFIG_SNAPSHOT_PAGE_BYTES);
    report->target_valid = (after.state == CONFIG_SNAP_PAGE_VALID) ? 1u : 0u;
    if (!report->target_valid) result = CONFIG_SAVE_UNCERTAIN;
  } else {
    report->target_valid = 0u;
    result = CONFIG_SAVE_UNCERTAIN;
  }
  if (read_page(io, source_page, work_pages[source_page]) == CONFIG_IO_OK) {
    report->source_hash = config_snapshot_crc32(work_pages[source_page], CONFIG_SNAPSHOT_PAGE_BYTES);
    report->source_preserved = (report->source_hash == expected_source_hash) ? 1u : 0u;
    if (!report->source_preserved) result = CONFIG_SAVE_UNCERTAIN;
  } else {
    report->source_preserved = 0u;
    result = CONFIG_SAVE_UNCERTAIN;
  }
done:
  io->lock(io->ctx);
  report->result = result;
  return result;
}

static int legacy_header_like(const uint8_t *page) {
  uint16_t h = get16(page);
  return h == 0x0000u || h == 0xEEEEu;
}

config_save_result_t config_snapshot_service_discard_inactive(const config_flash_backend_t *io,
                                                              const config_snapshot_rules_t *rules,
                                                              const config_save_permissions_t *perm,
                                                              config_discard_report_t *report) {
  if (report) memset(report, 0, sizeof(*report));
  if (report) { report->active_page = 0xFFu; report->discarded_page = 0xFFu; }
  if (!io || !rules || !perm || !report) return CONFIG_SAVE_REFUSED;
  if (!permissions_ok(perm) || !perm->service_mode) return CONFIG_SAVE_REFUSED;
  if (!backend_common_ok(io)) return CONFIG_SAVE_REFUSED;

  if (read_page(io, 0u, work_pages[0]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  if (read_page(io, 1u, work_pages[1]) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  config_snapshot_page_t pg[2];
  for (uint8_t p = 0u; p < 2u; p++) {
    config_snapshot_inspect_page(work_pages[p], rules, &pg[p]);
  }
  int like[2];
  like[0] = new_format_like(work_pages[0], &pg[0]);
  like[1] = new_format_like(work_pages[1], &pg[1]);
  int erased[2];
  erased[0] = all_ff(work_pages[0], CONFIG_SNAPSHOT_PAGE_BYTES);
  erased[1] = all_ff(work_pages[1], CONFIG_SNAPSHOT_PAGE_BYTES);

  int kept = -1, discarded = -1;
  if (pg[0].state == CONFIG_SNAP_PAGE_VALID && pg[1].state != CONFIG_SNAP_PAGE_VALID &&
      !erased[1] && !legacy_header_like(work_pages[1])) {
    kept = 0; discarded = 1;
  } else if (pg[1].state == CONFIG_SNAP_PAGE_VALID && pg[0].state != CONFIG_SNAP_PAGE_VALID &&
             !erased[0] && !legacy_header_like(work_pages[0])) {
    kept = 1; discarded = 0;
  } else if (!like[0] && !erased[0] && get16(work_pages[0]) == 0x0000u &&
             like[1] && pg[1].state != CONFIG_SNAP_PAGE_VALID) {
    kept = 0; discarded = 1;
  } else if (!like[1] && !erased[1] && get16(work_pages[1]) == 0x0000u &&
             like[0] && pg[0].state != CONFIG_SNAP_PAGE_VALID) {
    kept = 1; discarded = 0;
  } else if (erased[1] && !erased[0] && like[0] && pg[0].state != CONFIG_SNAP_PAGE_VALID) {
    kept = 1; discarded = 0;
  } else if (erased[0] && !erased[1] && like[1] && pg[1].state != CONFIG_SNAP_PAGE_VALID) {
    kept = 0; discarded = 1;
  }

  if (discarded < 0) {
    if ((erased[0] && erased[1]) ||
        (pg[0].state == CONFIG_SNAP_PAGE_VALID && (erased[1] || pg[1].state == CONFIG_SNAP_PAGE_VALID)) ||
        (pg[1].state == CONFIG_SNAP_PAGE_VALID && erased[0])) {
      return CONFIG_SAVE_NO_CHANGE;
    }
    return CONFIG_SAVE_REFUSED;
  }
  report->active_page = (uint8_t)kept;
  report->discarded_page = (uint8_t)discarded;
  report->active_hash = config_snapshot_crc32(work_pages[kept], CONFIG_SNAPSHOT_PAGE_BYTES);
  report->active_preserved = 1u;
  if (!io_ready(io, 0u)) return CONFIG_SAVE_IO_ERROR;
  if (io->unlock(io->ctx) != CONFIG_IO_OK) return CONFIG_SAVE_IO_ERROR;
  config_save_result_t result = CONFIG_SAVE_OK;
  if (io->erase_page(io->ctx, (uint8_t)discarded) != CONFIG_IO_OK) {
    result = CONFIG_SAVE_IO_ERROR;
  } else if (read_page(io, (uint8_t)discarded, work_pages[discarded]) != CONFIG_IO_OK ||
             !all_ff(work_pages[discarded], CONFIG_SNAPSHOT_PAGE_BYTES)) {
    result = CONFIG_SAVE_UNCERTAIN;
  }
  if (read_page(io, (uint8_t)kept, work_pages[kept]) != CONFIG_IO_OK ||
      config_snapshot_crc32(work_pages[kept], CONFIG_SNAPSHOT_PAGE_BYTES) != report->active_hash) {
    report->active_preserved = 0u;
    result = CONFIG_SAVE_UNCERTAIN;
  } else if (pg[kept].state == CONFIG_SNAP_PAGE_VALID) {
    config_snapshot_page_t after;
    config_snapshot_inspect_page(work_pages[kept], rules, &after);
    if (after.state != CONFIG_SNAP_PAGE_VALID) {
      report->active_preserved = 0u;
      result = CONFIG_SAVE_UNCERTAIN;
    }
  }
  io->lock(io->ctx);
  report->result = result;
  return result;
}
