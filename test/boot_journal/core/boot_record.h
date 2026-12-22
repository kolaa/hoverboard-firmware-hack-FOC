/*
 * Boot journal record codec.
 *
 * Records are 32-byte slots. All multi-byte fields are little endian and are
 * encoded/decoded byte by byte: nothing here depends on struct packing or on
 * the host endianness.
 *
 * Layout (ARM-12.1 section 2.2):
 *   0..3   magic "B12H" (header) or "B12R" (entry)
 *   4..7   installation_id
 *   8..11  generation (>= 1)
 *   12..15 boot_counter (header: previous_limit)
 *   16..19 bitwise complement of 12..15
 *   20..23 CRC32/ISO-HDLC of the 12-byte UID
 *   24..27 CRC32/ISO-HDLC over bytes 0..23 and 28..29
 *   28..29 slot number (uint16)
 *   30..31 commit, 0xFFFF until the body is verified, then 0xA55A
 */
#ifndef BOOT_JOURNAL_BOOT_RECORD_H
#define BOOT_JOURNAL_BOOT_RECORD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BOOT_SLOT_SIZE 32
#define BOOT_SLOTS_PER_PAGE 64
#define BOOT_ENTRY_SLOTS 63
#define BOOT_PAGE_SIZE 2048
#define BOOT_COMMIT_VALUE 0xA55Au

typedef struct {
  uint8_t uid[12];
  uint32_t installation_id;
} boot_binding_t;

typedef enum { BOOT_MAGIC_HEADER = 0, BOOT_MAGIC_ENTRY } boot_magic_t;

typedef struct {
  boot_magic_t magic;
  uint32_t generation;
  uint32_t counter; /* previous_limit for a header */
  uint16_t slot;    /* 0 for a header, 1..63 for an entry */
} boot_record_fields_t;

typedef struct {
  boot_magic_t magic;
  uint32_t installation_id;
  uint32_t generation;
  uint32_t counter;
  uint16_t slot;
  uint16_t commit;
} boot_record_decoded_t;

/* E: all FF; P: provable prefix of the intended write; V: fully valid and
 * committed; X: everything else (ambiguous is always X). */
typedef enum { BOOT_COPY_E = 0, BOOT_COPY_P, BOOT_COPY_V, BOOT_COPY_X } boot_copy_state_t;

typedef enum {
  BOOT_RECORD_OK = 0,
  BOOT_RECORD_ERR_MAGIC,
  BOOT_RECORD_ERR_INSTALLATION,
  BOOT_RECORD_ERR_UID,
  BOOT_RECORD_ERR_COMPLEMENT,
  BOOT_RECORD_ERR_CRC,
  BOOT_RECORD_ERR_GENERATION,
  BOOT_RECORD_ERR_SLOT,
  BOOT_RECORD_ERR_COUNTER,
  BOOT_RECORD_ERR_COMMIT
} boot_record_error_t;

uint32_t boot_crc32(const uint8_t *data, size_t length);
uint32_t boot_uid_crc(const uint8_t uid[12]);

void boot_record_encode(uint8_t out[BOOT_SLOT_SIZE], const boot_record_fields_t *fields,
                        const boot_binding_t *binding);

/* Structural decode: magic, installation, UID checksum, complement, CRC and
 * generation. It does not compare slot/counter with a caller expectation and
 * does not require a commit. */
boot_record_error_t boot_record_decode(const uint8_t slot[BOOT_SLOT_SIZE], const boot_binding_t *binding,
                                       boot_record_decoded_t *out);

bool boot_slot_is_erased(const uint8_t slot[BOOT_SLOT_SIZE]);

/* State of one mirror copy relative to the exact expected record. */
boot_copy_state_t boot_record_copy_state(const uint8_t slot[BOOT_SLOT_SIZE], const boot_binding_t *binding,
                                         const boot_record_fields_t *expected, boot_record_decoded_t *decoded,
                                         boot_record_error_t *detail);

/* Header copy: E, V (structurally valid and committed) or X. A partial header
 * is X: it is never completed in place. */
boot_copy_state_t boot_record_header_state(const uint8_t slot[BOOT_SLOT_SIZE], const boot_binding_t *binding,
                                           boot_record_decoded_t *decoded, boot_record_error_t *detail);

#endif /* BOOT_JOURNAL_BOOT_RECORD_H */
