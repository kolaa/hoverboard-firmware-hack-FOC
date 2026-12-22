#include "oracle.h"

#include <string.h>

uint32_t oracle_crc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return ~crc;
}

static void oracle_put32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}

void oracle_encode(uint8_t out[BOOT_SLOT_SIZE], const boot_binding_t *binding, boot_magic_t magic,
                   uint32_t generation, uint32_t counter, uint16_t slot_number, uint16_t commit) {
  memset(out, 0xFF, BOOT_SLOT_SIZE);
  out[0] = 'B';
  out[1] = '1';
  out[2] = '2';
  out[3] = (magic == BOOT_MAGIC_HEADER) ? 'H' : 'R';
  oracle_put32(out + 4, binding->installation_id);
  oracle_put32(out + 8, generation);
  oracle_put32(out + 12, counter);
  oracle_put32(out + 16, ~counter);
  oracle_put32(out + 20, oracle_crc32(binding->uid, 12));
  out[28] = (uint8_t)slot_number;
  out[29] = (uint8_t)(slot_number >> 8);

  /* CRC over 0..23 and 28..29: build that byte string explicitly. */
  uint8_t covered[26];
  memcpy(covered, out, 24);
  memcpy(covered + 24, out + 28, 2);
  oracle_put32(out + 24, oracle_crc32(covered, sizeof(covered)));

  out[30] = (uint8_t)commit;
  out[31] = (uint8_t)(commit >> 8);
}

bool oracle_previous_limit(uint32_t generation, uint32_t *limit) {
  if (generation == 0) {
    return false;
  }
  uint64_t v = 63ull * ((uint64_t)generation - 1);
  if (v > 0xFFFFFFFFull) {
    return false;
  }
  *limit = (uint32_t)v;
  return true;
}

bool oracle_next_counter(uint32_t previous_limit, uint32_t slot, uint32_t *counter) {
  if (slot < 1 || slot > 63) {
    return false;
  }
  uint64_t v = (uint64_t)previous_limit + slot;
  if (v > 0xFFFFFFFEull) {
    return false;
  }
  *counter = (uint32_t)v;
  return true;
}

static uint32_t oracle_get32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static uint32_t oracle_get16(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8); }

oracle_header_t oracle_read_header(const uint8_t slot[BOOT_SLOT_SIZE], const boot_binding_t *binding) {
  oracle_header_t h = {ORACLE_HEADER_X, 0, 0};
  bool erased = true;
  for (int i = 0; i < BOOT_SLOT_SIZE; i++) {
    if (slot[i] != 0xFF) {
      erased = false;
      break;
    }
  }
  if (erased) {
    h.state = ORACLE_HEADER_E;
    return h;
  }
  if (slot[0] != 'B' || slot[1] != '1' || slot[2] != '2' || slot[3] != 'H') {
    return h;
  }
  uint32_t installation = oracle_get32(slot + 4);
  uint32_t generation = oracle_get32(slot + 8);
  uint32_t counter = oracle_get32(slot + 12);
  if (installation != binding->installation_id) {
    return h;
  }
  if (oracle_get32(slot + 20) != oracle_crc32(binding->uid, 12)) {
    return h;
  }
  if (oracle_get32(slot + 16) != ~counter) {
    return h;
  }
  uint8_t covered[26];
  memcpy(covered, slot, 24);
  memcpy(covered + 24, slot + 28, 2);
  if (oracle_get32(slot + 24) != oracle_crc32(covered, sizeof(covered))) {
    return h;
  }
  if (oracle_get16(slot + 28) != 0 || oracle_get16(slot + 30) != 0xA55A || generation == 0) {
    return h;
  }
  h.state = ORACLE_HEADER_V;
  h.generation = generation;
  h.previous_limit = counter;
  return h;
}
