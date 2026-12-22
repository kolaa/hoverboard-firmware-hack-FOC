/*
 * Independent oracle: its own CRC32 and record encoder, written without
 * calling any function of the implementation under test.
 */
#ifndef BOOT_JOURNAL_ORACLE_H
#define BOOT_JOURNAL_ORACLE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "boot_record.h"

uint32_t oracle_crc32(const uint8_t *data, size_t length);

void oracle_encode(uint8_t out[BOOT_SLOT_SIZE], const boot_binding_t *binding, boot_magic_t magic,
                   uint32_t generation, uint32_t counter, uint16_t slot_number, uint16_t commit);

/* 63*(generation-1) in uint64, false when it does not fit uint32. */
bool oracle_previous_limit(uint32_t generation, uint32_t *limit);

/* previous_limit + slot in uint64, false when above 0xFFFFFFFE. */
bool oracle_next_counter(uint32_t previous_limit, uint32_t slot, uint32_t *counter);

#endif /* BOOT_JOURNAL_ORACLE_H */
