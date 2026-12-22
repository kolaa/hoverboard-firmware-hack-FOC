/*
 * ARM-12.3 T0.1 B3: legacy configuration validation and read-only runtime.
 *
 * The legacy EEPROM format has no integrity proof for a group of fields. This
 * module classifies both pages, validates a complete variant-specific field
 * set before narrowing types, publishes one immutable RAM snapshot, and never
 * writes or unlocks Flash. Legacy save is rejected explicitly until B4.
 */
#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include <stdint.h>
#include "config_inspector.h"

#define CONFIG_STORE_MAX_INPUTS 2u

typedef struct {
  uint16_t write_key_virt;
  uint16_t expected_write_key;
  uint16_t i_max_virt;
  uint16_t n_max_virt;
  uint16_t input_base_virt;
  uint8_t input_count;
  int32_t i_max_limit;
  int32_t n_max_limit;
  int16_t input_min[CONFIG_STORE_MAX_INPUTS];
  int16_t input_max[CONFIG_STORE_MAX_INPUTS];
} config_usart_rules_t;

typedef struct {
  uint8_t input_count;
  uint16_t write_key;
  int16_t i_max;                    /* left limit, kept for B3 compatibility */
  int16_t n_max;
  int16_t i_max_left;
  int16_t i_max_right;
  int16_t n_max_left;
  int16_t n_max_right;
  uint8_t input_typ[CONFIG_STORE_MAX_INPUTS][2];
  int16_t input_min[CONFIG_STORE_MAX_INPUTS][2];
  int16_t input_mid[CONFIG_STORE_MAX_INPUTS][2];
  int16_t input_max[CONFIG_STORE_MAX_INPUTS][2];
} config_usart_snapshot_t;

/* Validate a complete USART/RC-style legacy field set. Returns 1 on success. */
int config_store_validate_usart(const config_inspection_t *insp,
                                const config_usart_rules_t *rules,
                                config_usart_snapshot_t *out);

typedef struct {
  uint16_t distance_virt;
  uint16_t min_cm;
  uint16_t max_cm;
} config_transpotter_rules_t;

/* Validate the separate Transpotter key 1337 / distance field. */
int config_store_validate_transpotter(const config_inspection_t *insp,
                                      const config_transpotter_rules_t *rules,
                                      uint16_t *distance_mm);

typedef enum {
  CONFIG_STORE_STATUS_UNINITIALIZED = 0,
  CONFIG_STORE_STATUS_EMPTY,
  CONFIG_STORE_STATUS_LEGACY_CANDIDATE,
  CONFIG_STORE_STATUS_NEW_VALID,
  CONFIG_STORE_STATUS_INTERRUPTED,
  CONFIG_STORE_STATUS_MIGRATION_REQUIRED,
  CONFIG_STORE_STATUS_AMBIGUOUS,
  CONFIG_STORE_STATUS_INVALID
} config_store_status_t;

/* Read-only load using the firmware adapter. Returns 0 for ambiguous/invalid. */
int config_store_load(void);
config_store_status_t config_store_status(void);
const char *config_store_status_name(config_store_status_t status);

/* ARM is not allowed for the two USART targets until service confirmation. */
int config_store_arm_allowed(void);
int config_store_get_usart_snapshot(config_usart_snapshot_t *out);
int config_store_get_transpotter_distance(uint16_t *distance_mm);

/* Debug read from the validated RAM snapshot; never touches Flash. */
int config_store_debug_value(uint16_t virt, uint16_t *value);

/* B3 explicitly rejects persistence; returns 0 and performs no Flash access. */
int config_store_save_legacy(void);

#endif /* CONFIG_STORE_H */
