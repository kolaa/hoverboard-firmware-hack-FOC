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

static bool oracle_all_ff(const uint8_t *data, int length) {
  for (int i = 0; i < length; i++) {
    if (data[i] != 0xFF) {
      return false;
    }
  }
  return true;
}

static bool oracle_body_full(const uint8_t slot[BOOT_SLOT_SIZE], const uint8_t expected[BOOT_SLOT_SIZE]) {
  for (int h = 0; h < 15; h++) {
    if (oracle_get16(slot + 2 * h) != oracle_get16(expected + 2 * h)) {
      return false;
    }
  }
  return true;
}

static bool oracle_is_prefix(const uint8_t obs[BOOT_SLOT_SIZE], const uint8_t expected[BOOT_SLOT_SIZE]) {
  bool open = true;
  bool written = false;
  for (int h = 0; h < 15; h++) {
    uint16_t o = oracle_get16(obs + 2 * h);
    uint16_t e = oracle_get16(expected + 2 * h);
    if (!open) {
      if (o != 0xFFFF) {
        return false;
      }
      continue;
    }
    if (o == e) {
      if (o != 0xFFFF) {
        written = true;
      }
      continue;
    }
    if (o == 0xFFFF) {
      if (e == 0xFFFF) {
        continue;
      }
      open = false;
      continue;
    }
    if ((o & e) != e) {
      return false;
    }
    written = true;
    open = false;
  }
  bool body_full = oracle_body_full(obs, expected);
  uint16_t commit = oracle_get16(obs + 30);
  if (body_full) {
    if (commit == 0xFFFF) {
      return written;
    }
    if (commit == 0xA55A) {
      return false;
    }
    return (commit & 0xA55A) == 0xA55A;
  }
  return commit == 0xFFFF && written;
}

typedef enum { OCOPY_E = 0, OCOPY_P, OCOPY_V, OCOPY_X } o_copy_t;

static o_copy_t oracle_copy_state(const uint8_t slot[BOOT_SLOT_SIZE], const uint8_t expected[BOOT_SLOT_SIZE]) {
  if (oracle_all_ff(slot, BOOT_SLOT_SIZE)) {
    return OCOPY_E;
  }
  if (memcmp(slot, expected, BOOT_SLOT_SIZE) == 0) {
    return OCOPY_V;
  }
  if (oracle_is_prefix(slot, expected)) {
    return OCOPY_P;
  }
  return OCOPY_X;
}

bool oracle_bank_is_full_valid(const uint8_t *page0, const uint8_t *page1, const boot_binding_t *binding,
                               uint32_t generation, uint32_t previous_limit) {
  oracle_header_t h0 = oracle_read_header(page0, binding);
  oracle_header_t h1 = oracle_read_header(page1, binding);
  if (h0.state != ORACLE_HEADER_V || h1.state != ORACLE_HEADER_V) {
    return false;
  }
  if (h0.generation != generation || h1.generation != generation) {
    return false;
  }
  if (h0.previous_limit != previous_limit || h1.previous_limit != previous_limit) {
    return false;
  }
  int pairs = 0;
  for (int slot = 1; slot <= BOOT_ENTRY_SLOTS; slot++) {
    uint64_t counter = (uint64_t)previous_limit + (uint64_t)slot;
    if (counter > 0xFFFFFFFEull) {
      return false;
    }
    uint8_t expected[BOOT_SLOT_SIZE];
    oracle_encode(expected, binding, BOOT_MAGIC_ENTRY, generation, (uint32_t)counter, (uint16_t)slot, 0xA55A);
    const uint8_t *a = page0 + slot * BOOT_SLOT_SIZE;
    const uint8_t *b = page1 + slot * BOOT_SLOT_SIZE;
    o_copy_t ca = oracle_copy_state(a, expected);
    o_copy_t cb = oracle_copy_state(b, expected);
    bool reachable;
    if (ca == OCOPY_E && cb == OCOPY_E) {
      return false; /* bank not full */
    } else if (ca == OCOPY_V && cb == OCOPY_V) {
      reachable = true;
      pairs++;
    } else if (ca == OCOPY_P && cb == OCOPY_E) {
      reachable = oracle_get16(a + 30) == 0xFFFF;
    } else if (ca == OCOPY_P && cb == OCOPY_P) {
      if (!oracle_body_full(a, expected)) {
        reachable = false;
      } else {
        uint16_t cma = oracle_get16(a + 30);
        uint16_t cmb = oracle_get16(b + 30);
        if (cma == 0xFFFF) {
          reachable = cmb == 0xFFFF;
        } else {
          reachable = oracle_body_full(b, expected) && memcmp(a, b, 30) == 0 && cmb == 0xFFFF;
        }
      }
    } else if (ca == OCOPY_V && cb == OCOPY_P) {
      reachable = memcmp(a, b, 30) == 0;
    } else {
      reachable = false;
    }
    if (!reachable) {
      return false;
    }
  }
  return pairs >= 1;
}
