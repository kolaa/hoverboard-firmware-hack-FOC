/*
 * ARM-12.3 T0.1 B4: read-only inspection of atomic USART configuration
 * snapshots. One 2048-byte EEPROM page contains one self-contained snapshot.
 * All multi-byte fields are little-endian.
 *
 * Layout (offsets from page base):
 *   0..3    magic        "CFG4" (0x34474643)
 *   4..5    version      u16  1
 *   6..7    total_len    u16  48 + payload_len + 2
 *   8..9    profile_id   u16  board_profile_id_t
 *   10..11  board_variant u16 BOARD_VARIANT
 *   12..13  variant_code u16  CONFIG_VARIANT_CODE_USART
 *   14..15  schema_id    u16  1 (USART/RC)
 *   16..19  generation   u32  monotonic, >= 1
 *   20..31  uid          12 bytes MCU unique ID
 *   32..33  payload_len  u16  24 (single input) or 38 (dual input)
 *   34..35  reserved0    u16  must be 0
 *   36..39  payload_crc  u32  CRC32 over payload
 *   40..43  reserved1    u32  must be 0
 *   44..47  header_crc   u32  CRC32 over header bytes 0..43
 *   48..    payload      schema 1 (both motors + both channels)
 *   last 2  commit16     u16  0xA55A
 * Trailing page bytes after total_len must be 0xFF.
 */
#ifndef CONFIG_SNAPSHOT_H
#define CONFIG_SNAPSHOT_H

#include <stddef.h>
#include <stdint.h>

#define CONFIG_SNAPSHOT_PAGE_BYTES   2048u
#define CONFIG_SNAPSHOT_HEADER_SIZE  48u
#define CONFIG_SNAPSHOT_MAGIC        0x34474643u  /* "CFG4" */
#define CONFIG_SNAPSHOT_VERSION      1u
#define CONFIG_SNAPSHOT_COMMIT       0xA55Au
#define CONFIG_SNAPSHOT_SCHEMA_USART 1u
#define CONFIG_SNAPSHOT_MAX_INPUTS   2u
#define CONFIG_SNAPSHOT_MAX_PAYLOAD  38u

typedef enum {
  CONFIG_VARIANT_CODE_USART = 2
} config_variant_code_t;

typedef struct {
  uint16_t profile_id;
  uint16_t board_variant;
  uint16_t variant_code;
  uint16_t schema_id;
  uint8_t uid[12];
} config_binding_t;

typedef struct {
  uint32_t generation;
  uint8_t schema_id;
  uint8_t input_count;
  int16_t i_max_left;
  int16_t i_max_right;
  int16_t n_max_left;
  int16_t n_max_right;
  uint8_t input_typ[CONFIG_SNAPSHOT_MAX_INPUTS][2];
  int16_t input_min[CONFIG_SNAPSHOT_MAX_INPUTS][2];
  int16_t input_mid[CONFIG_SNAPSHOT_MAX_INPUTS][2];
  int16_t input_max[CONFIG_SNAPSHOT_MAX_INPUTS][2];
} config_logical_t;

typedef struct {
  config_binding_t binding;
  uint8_t input_count;
  int32_t i_max_limit;
  int32_t n_max_limit;
  int16_t input_min[CONFIG_SNAPSHOT_MAX_INPUTS];
  int16_t input_max[CONFIG_SNAPSHOT_MAX_INPUTS];
} config_snapshot_rules_t;

typedef enum {
  CONFIG_SNAP_PAGE_ERASED = 0,
  CONFIG_SNAP_PAGE_VALID,
  CONFIG_SNAP_PAGE_INCOMPLETE,
  CONFIG_SNAP_PAGE_CORRUPT
} config_snapshot_page_state_t;

typedef enum {
  CONFIG_SNAP_OK = 0,
  CONFIG_SNAP_ERR_MAGIC,
  CONFIG_SNAP_ERR_HEADER,
  CONFIG_SNAP_ERR_BINDING,
  CONFIG_SNAP_ERR_LENGTH,
  CONFIG_SNAP_ERR_CRC,
  CONFIG_SNAP_ERR_PAYLOAD,
  CONFIG_SNAP_ERR_COMMIT
} config_snapshot_error_t;

typedef struct {
  config_snapshot_page_state_t state;
  config_snapshot_error_t error;
  config_logical_t logical;
  uint32_t generation;
  uint16_t total_len;
  uint16_t commit_offset;
} config_snapshot_page_t;

typedef enum {
  CONFIG_SELECT_EMPTY = 0,
  CONFIG_SELECT_VALID,
  CONFIG_SELECT_INTERRUPTED,
  CONFIG_SELECT_INVALID
} config_selection_status_t;

typedef struct {
  config_selection_status_t status;
  config_snapshot_page_t pages[2];
  config_logical_t active;
  int8_t active_page;
} config_selection_t;

uint32_t config_snapshot_crc32(const uint8_t *data, size_t length);
uint16_t config_snapshot_payload_len(uint8_t schema_id, uint8_t input_count);
int config_snapshot_validate(const config_logical_t *logical, const config_binding_t *binding,
                             const config_snapshot_rules_t *rules);
void config_snapshot_inspect_page(const uint8_t page[CONFIG_SNAPSHOT_PAGE_BYTES],
                                  const config_snapshot_rules_t *rules,
                                  config_snapshot_page_t *out);
config_selection_status_t config_snapshot_select(const config_snapshot_page_t pages[2],
                                                 const config_snapshot_rules_t *rules,
                                                 config_selection_t *out);

#endif /* CONFIG_SNAPSHOT_H */
