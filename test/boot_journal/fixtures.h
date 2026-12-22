/*
 * Test fixtures: literal reference records from the plan and helpers that
 * build flash images through the independent oracle encoder.
 */
#ifndef BOOT_JOURNAL_FIXTURES_H
#define BOOT_JOURNAL_FIXTURES_H

#include <stddef.h>
#include <stdint.h>

#include "boot_journal.h"
#include "boot_record.h"
#include "flash_model.h"

#define FIXTURE_REFERENCE_COUNT 7

extern const boot_binding_t FIXTURE_BINDING;

const uint8_t *fixture_reference(size_t index);

void fixture_clear(flash_image_t *image);
void fixture_write_slot(flash_image_t *image, int page, int slot, const uint8_t bytes[BOOT_SLOT_SIZE]);

/* Writes a record to both mirror pages of a bank. */
void fixture_write_record(flash_image_t *image, int bank, int slot, uint32_t generation, uint32_t counter,
                          uint16_t slot_number, uint16_t commit);
void fixture_write_header(flash_image_t *image, int bank, uint32_t generation, uint32_t previous_limit,
                          uint16_t commit);
void fixture_write_header_binding(flash_image_t *image, int bank, const boot_binding_t *binding,
                                  uint32_t generation, uint32_t previous_limit, uint16_t commit);

/* Storage adapter over the RAM flash model. */
boot_storage_t fixture_storage(flash_t *flash);

#endif /* BOOT_JOURNAL_FIXTURES_H */
