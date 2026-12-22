/*
 * Firmware read-only adapter for the legacy EEPROM pages.
 * Only volatile half-word loads are allowed here; there is no unlock, erase,
 * program or format path.
 */
#ifndef CONFIG_FLASH_READ_H
#define CONFIG_FLASH_READ_H

#include <stdint.h>

/* Matches config_read_word_fn: return 0 on success, non-zero on error. */
int config_flash_read_word(void *ctx, uint32_t address, uint16_t *value);

#endif /* CONFIG_FLASH_READ_H */
