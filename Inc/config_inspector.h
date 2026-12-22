/*
 * ARM-12.3 T0.1 B3: read-only inspector for the legacy two-page EEPROM.
 *
 * This module has no Flash write API and no HAL dependency. It only asks a
 * caller-supplied read callback for aligned 16-bit words inside the two fixed
 * 2048-byte pages. The callback is responsible for the actual memory access;
 * every address is validated here before the callback is invoked.
 */
#ifndef CONFIG_INSPECTOR_H
#define CONFIG_INSPECTOR_H

#include <stdint.h>

#define CONFIG_INSPECTOR_PAGE0_ADDR  0x08010000u
#define CONFIG_INSPECTOR_PAGE1_ADDR  0x08020000u
#define CONFIG_INSPECTOR_PAGE_BYTES  2048u
#define CONFIG_INSPECTOR_MAX_VARS    19u
#define CONFIG_INSPECTOR_MAX_SLOTS   511u

/* Legacy page headers. */
#define CONFIG_LEGACY_ERASED          0xFFFFu
#define CONFIG_LEGACY_RECEIVE         0xEEEEu
#define CONFIG_LEGACY_VALID           0x0000u

typedef enum {
  CONFIG_PAGE_ERASED = 0,
  CONFIG_PAGE_VALID,
  CONFIG_PAGE_RECEIVE,
  CONFIG_PAGE_UNKNOWN_HEADER,
  CONFIG_PAGE_INCOMPLETE_ERASE,
  CONFIG_PAGE_DIRTY_TAIL,
  CONFIG_PAGE_PARTIAL_SLOT,
  CONFIG_PAGE_ADDRESS_CONFLICT,
  CONFIG_PAGE_READ_ERROR
} config_page_state_t;

typedef enum {
  CONFIG_INSPECT_EMPTY = 0,
  CONFIG_INSPECT_LEGACY_CANDIDATE,
  CONFIG_INSPECT_AMBIGUOUS
} config_inspection_status_t;

typedef struct {
  config_page_state_t state;
  uint16_t occupied_slots;
} config_page_info_t;

typedef struct {
  uint16_t virt;
  uint16_t value;
  uint8_t found;
} config_value_t;

typedef struct {
  config_page_info_t pages[2];
  config_inspection_status_t status;
  int8_t valid_page;                 /* 0 or 1 for a candidate, -1 otherwise */
  uint8_t value_count;
  config_value_t values[CONFIG_INSPECTOR_MAX_VARS];
} config_inspection_t;

/* Return 0 on a successful half-word read, non-zero on a read error. */
typedef int (*config_read_word_fn)(void *ctx, uint32_t address, uint16_t *value);

/*
 * Classify both pages completely before choosing. allowed_virt lists the
 * virtual addresses of the selected variant; an occupied slot with any other
 * address is an address conflict. Returns the combined status.
 */
config_inspection_status_t config_store_inspect(config_read_word_fn read, void *ctx,
                                                const uint16_t *allowed_virt, uint8_t allowed_count,
                                                config_inspection_t *out);

/* Return 1 and the latest value if the virtual address was found. */
int config_store_lookup(const config_inspection_t *insp, uint16_t virt, uint16_t *value);

#endif /* CONFIG_INSPECTOR_H */
