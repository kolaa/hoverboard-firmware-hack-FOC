/* Test-side canonical CFG4 page builder (no production writer is present). */
#ifndef CONFIG_SNAPSHOT_FIXTURE_H
#define CONFIG_SNAPSHOT_FIXTURE_H

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "config_snapshot.h"

static inline void fx_put16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)(v >> 8);
}

static inline void fx_put32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)((v >> 8) & 0xFFu);
  p[2] = (uint8_t)((v >> 16) & 0xFFu);
  p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

static inline void fx_binding(config_binding_t *b, int zero_uid) {
  memset(b, 0, sizeof(*b));
  b->profile_id = 1u;
  b->board_variant = 0u;
  b->variant_code = CONFIG_VARIANT_CODE_USART;
  b->schema_id = CONFIG_SNAPSHOT_SCHEMA_USART;
  for (unsigned i = 0; i < sizeof(b->uid); i++) {
    b->uid[i] = zero_uid ? 0u : (uint8_t)(0x10u + i);
  }
}

static inline void fx_rules(config_snapshot_rules_t *r, const config_binding_t *b,
                            uint8_t input_count) {
  memset(r, 0, sizeof(*r));
  r->binding = *b;
  r->input_count = input_count;
  r->i_max_limit = 12000;
  r->n_max_limit = 16000;
  r->input_min[0] = -1000;
  r->input_max[0] = 1000;
  r->input_min[1] = -1000;
  r->input_max[1] = 1000;
}

static inline void fx_logical(config_logical_t *l, uint32_t generation,
                              uint8_t input_count, int16_t i_max, int16_t n_max) {
  memset(l, 0, sizeof(*l));
  l->generation = generation;
  l->schema_id = CONFIG_SNAPSHOT_SCHEMA_USART;
  l->input_count = input_count;
  l->i_max_left = l->i_max_right = i_max;
  l->n_max_left = l->n_max_right = n_max;
  for (uint8_t i = 0; i < input_count; i++) {
    for (int ch = 0; ch < 2; ch++) {
      l->input_typ[i][ch] = 2u;
      l->input_min[i][ch] = -1000;
      l->input_mid[i][ch] = 0;
      l->input_max[i][ch] = 1000;
    }
  }
}

static inline uint16_t fx_encode_page(const config_logical_t *l, const config_binding_t *b,
                                      const config_snapshot_rules_t *r,
                                      uint8_t *page, size_t page_size) {
  (void)r;
  if (!l || !b || !page || page_size < CONFIG_SNAPSHOT_PAGE_BYTES) return 0u;
  uint16_t payload_len = config_snapshot_payload_len(l->schema_id, l->input_count);
  if (payload_len == 0u) return 0u;
  uint16_t total_len = (uint16_t)(CONFIG_SNAPSHOT_HEADER_SIZE + payload_len + 2u);
  memset(page, 0xFF, CONFIG_SNAPSHOT_PAGE_BYTES);

  uint8_t *payload = page + CONFIG_SNAPSHOT_HEADER_SIZE;
  fx_put16(payload + 0u, (uint16_t)l->i_max_left);
  fx_put16(payload + 2u, (uint16_t)l->i_max_right);
  fx_put16(payload + 4u, (uint16_t)l->n_max_left);
  fx_put16(payload + 6u, (uint16_t)l->n_max_right);
  payload[8] = l->input_count;
  payload[9] = 0u;
  for (uint8_t i = 0; i < l->input_count; i++) {
    uint8_t *p = payload + 10u + 14u * i;
    p[0] = l->input_typ[i][0];
    p[1] = l->input_typ[i][1];
    fx_put16(p + 2u, (uint16_t)l->input_min[i][0]);
    fx_put16(p + 4u, (uint16_t)l->input_mid[i][0]);
    fx_put16(p + 6u, (uint16_t)l->input_max[i][0]);
    fx_put16(p + 8u, (uint16_t)l->input_min[i][1]);
    fx_put16(p + 10u, (uint16_t)l->input_mid[i][1]);
    fx_put16(p + 12u, (uint16_t)l->input_max[i][1]);
  }

  fx_put16(page + 0u, (uint16_t)CONFIG_SNAPSHOT_MAGIC);
  page[2] = 0x47u;
  page[3] = 0x34u;
  fx_put16(page + 4u, CONFIG_SNAPSHOT_VERSION);
  fx_put16(page + 6u, total_len);
  fx_put16(page + 8u, b->profile_id);
  fx_put16(page + 10u, b->board_variant);
  fx_put16(page + 12u, b->variant_code);
  fx_put16(page + 14u, b->schema_id);
  fx_put32(page + 16u, l->generation);
  memcpy(page + 20u, b->uid, sizeof(b->uid));
  fx_put16(page + 32u, payload_len);
  fx_put16(page + 34u, 0u);
  fx_put32(page + 36u, config_snapshot_crc32(payload, payload_len));
  fx_put32(page + 40u, 0u);
  fx_put32(page + 44u, config_snapshot_crc32(page, 44u));
  fx_put16(page + CONFIG_SNAPSHOT_HEADER_SIZE + payload_len, CONFIG_SNAPSHOT_COMMIT);
  return total_len;
}

#endif /* CONFIG_SNAPSHOT_FIXTURE_H */
