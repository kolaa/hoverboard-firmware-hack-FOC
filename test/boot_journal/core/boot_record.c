#include "boot_record.h"

#include <string.h>

static const uint8_t MAGIC_HEADER[4] = {'B', '1', '2', 'H'};
static const uint8_t MAGIC_ENTRY[4] = {'B', '1', '2', 'R'};

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

static uint32_t get_u32(const uint8_t *p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void put_u16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)(v & 0xFF);
  p[1] = (uint8_t)((v >> 8) & 0xFF);
  p[2] = (uint8_t)((v >> 16) & 0xFF);
  p[3] = (uint8_t)((v >> 24) & 0xFF);
}

static uint32_t crc32_step(uint32_t crc, uint8_t byte) {
  crc ^= byte;
  for (int bit = 0; bit < 8; bit++) {
    uint32_t mask = (uint32_t)(-(int32_t)(crc & 1u));
    crc = (crc >> 1) ^ (0xEDB88320u & mask);
  }
  return crc;
}

uint32_t boot_crc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < length; i++) {
    crc = crc32_step(crc, data[i]);
  }
  return crc ^ 0xFFFFFFFFu;
}

uint32_t boot_uid_crc(const uint8_t uid[12]) { return boot_crc32(uid, 12); }

/* CRC field covers bytes 0..23 and 28..29, skipping itself and the commit. */
static uint32_t record_crc(const uint8_t slot[BOOT_SLOT_SIZE]) {
  uint32_t crc = 0xFFFFFFFFu;
  for (int i = 0; i < 24; i++) {
    crc = crc32_step(crc, slot[i]);
  }
  for (int i = 28; i < 30; i++) {
    crc = crc32_step(crc, slot[i]);
  }
  return crc ^ 0xFFFFFFFFu;
}

void boot_record_encode(uint8_t out[BOOT_SLOT_SIZE], const boot_record_fields_t *fields,
                        const boot_binding_t *binding) {
  memset(out, 0xFF, BOOT_SLOT_SIZE);
  const uint8_t *magic = (fields->magic == BOOT_MAGIC_HEADER) ? MAGIC_HEADER : MAGIC_ENTRY;
  memcpy(out, magic, 4);
  put_u32(out + 4, binding->installation_id);
  put_u32(out + 8, fields->generation);
  put_u32(out + 12, fields->counter);
  put_u32(out + 16, ~fields->counter);
  put_u32(out + 20, boot_uid_crc(binding->uid));
  put_u16(out + 28, fields->slot);
  put_u32(out + 24, record_crc(out));
  put_u16(out + 30, BOOT_COMMIT_VALUE);
}

bool boot_slot_is_erased(const uint8_t slot[BOOT_SLOT_SIZE]) {
  for (int i = 0; i < BOOT_SLOT_SIZE; i++) {
    if (slot[i] != 0xFF) {
      return false;
    }
  }
  return true;
}

boot_record_error_t boot_record_decode(const uint8_t slot[BOOT_SLOT_SIZE], const boot_binding_t *binding,
                                       boot_record_decoded_t *out) {
  boot_record_error_t err = BOOT_RECORD_OK;
  memset(out, 0, sizeof(*out));

  if (memcmp(slot, MAGIC_HEADER, 4) == 0) {
    out->magic = BOOT_MAGIC_HEADER;
  } else if (memcmp(slot, MAGIC_ENTRY, 4) == 0) {
    out->magic = BOOT_MAGIC_ENTRY;
  } else {
    return BOOT_RECORD_ERR_MAGIC;
  }

  out->installation_id = get_u32(slot + 4);
  out->generation = get_u32(slot + 8);
  out->counter = get_u32(slot + 12);
  out->slot = get_u16(slot + 28);
  out->commit = get_u16(slot + 30);

  if (out->installation_id != binding->installation_id) {
    err = BOOT_RECORD_ERR_INSTALLATION;
  } else if (get_u32(slot + 20) != boot_uid_crc(binding->uid)) {
    err = BOOT_RECORD_ERR_UID;
  } else if (get_u32(slot + 16) != ~out->counter) {
    err = BOOT_RECORD_ERR_COMPLEMENT;
  } else if (get_u32(slot + 24) != record_crc(slot)) {
    err = BOOT_RECORD_ERR_CRC;
  } else if (out->generation == 0) {
    err = BOOT_RECORD_ERR_GENERATION;
  }
  return err;
}

/* True when every non-FF halfword of obs is a reachable prefix of exp in the
 * fixed programming order, the skipped FFFF halfwords do not end the body,
 * and the commit is only touched after the whole body is present. */
static bool is_provable_prefix(const uint8_t obs[BOOT_SLOT_SIZE], const uint8_t exp[BOOT_SLOT_SIZE]) {
  bool prefix_open = true;
  bool written = false;

  for (int h = 0; h < 15; h++) {
    uint16_t o = get_u16(obs + 2 * h);
    uint16_t e = get_u16(exp + 2 * h);
    if (!prefix_open) {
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
        continue; /* this halfword is skipped by the writer */
      }
      prefix_open = false;
      continue;
    }
    /* Partial programming: only bits the target clears may be cleared. */
    if ((o & e) != e) {
      return false;
    }
    written = true;
    prefix_open = false;
  }

  bool body_full = true;
  for (int h = 0; h < 15; h++) {
    if (get_u16(obs + 2 * h) != get_u16(exp + 2 * h)) {
      body_full = false;
      break;
    }
  }
  uint16_t commit = get_u16(obs + 30);
  if (body_full) {
    if (commit == 0xFFFF) {
      return written;
    }
    if (commit == BOOT_COMMIT_VALUE) {
      return false; /* would be V; if it is not, it is X */
    }
    return (commit & BOOT_COMMIT_VALUE) == BOOT_COMMIT_VALUE;
  }
  return commit == 0xFFFF && written;
}

static bool fields_match(const boot_record_decoded_t *d, const boot_record_fields_t *e) {
  return d->magic == e->magic && d->generation == e->generation && d->counter == e->counter &&
         d->slot == e->slot;
}

boot_copy_state_t boot_record_copy_state(const uint8_t slot[BOOT_SLOT_SIZE], const boot_binding_t *binding,
                                         const boot_record_fields_t *expected, boot_record_decoded_t *decoded,
                                         boot_record_error_t *detail) {
  if (detail != NULL) {
    *detail = BOOT_RECORD_OK;
  }
  if (boot_slot_is_erased(slot)) {
    memset(decoded, 0, sizeof(*decoded));
    return BOOT_COPY_E;
  }

  boot_record_error_t err = boot_record_decode(slot, binding, decoded);
  if (err == BOOT_RECORD_OK && decoded->commit == BOOT_COMMIT_VALUE && fields_match(decoded, expected)) {
    return BOOT_COPY_V;
  }

  uint8_t exp[BOOT_SLOT_SIZE];
  boot_record_encode(exp, expected, binding);
  if (is_provable_prefix(slot, exp)) {
    return BOOT_COPY_P;
  }

  if (detail != NULL) {
    if (err != BOOT_RECORD_OK) {
      *detail = err;
    } else if (decoded->magic != expected->magic) {
      *detail = BOOT_RECORD_ERR_MAGIC;
    } else if (decoded->generation != expected->generation) {
      *detail = BOOT_RECORD_ERR_GENERATION;
    } else if (decoded->counter != expected->counter) {
      *detail = BOOT_RECORD_ERR_COUNTER;
    } else if (decoded->slot != expected->slot) {
      *detail = BOOT_RECORD_ERR_SLOT;
    } else {
      *detail = BOOT_RECORD_ERR_COMMIT;
    }
  }
  return BOOT_COPY_X;
}

boot_copy_state_t boot_record_header_state(const uint8_t slot[BOOT_SLOT_SIZE], const boot_binding_t *binding,
                                           boot_record_decoded_t *decoded, boot_record_error_t *detail) {
  if (detail != NULL) {
    *detail = BOOT_RECORD_OK;
  }
  if (boot_slot_is_erased(slot)) {
    memset(decoded, 0, sizeof(*decoded));
    return BOOT_COPY_E;
  }
  boot_record_error_t err = boot_record_decode(slot, binding, decoded);
  if (err == BOOT_RECORD_OK) {
    if (decoded->magic != BOOT_MAGIC_HEADER) {
      err = BOOT_RECORD_ERR_MAGIC;
    } else if (decoded->commit != BOOT_COMMIT_VALUE) {
      err = BOOT_RECORD_ERR_COMMIT;
    } else if (decoded->slot != 0) {
      err = BOOT_RECORD_ERR_SLOT;
    } else {
      return BOOT_COPY_V;
    }
  }
  if (detail != NULL) {
    *detail = err;
  }
  return BOOT_COPY_X;
}
