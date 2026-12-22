/*
 * ARM-12.3 T0.1 B4: atomic two-page configuration snapshots.
 *
 * One 2048-byte EEPROM page contains one self-contained snapshot. All
 * multi-byte fields are little-endian and aligned to their natural size.
 * The C structures below are never serialized directly; the encoder writes
 * the explicit byte layout below.
 *
 * Snapshot layout (offsets from the page base, page size 2048):
 *   0..3    magic        u32 LE  "CFG4" (0x34474643), outside legacy headers
 *   4..5    version      u16 LE  1
 *   6..7    total_len    u16 LE  48 + payload_len + 2 (<= 2048, even)
 *   8..9    profile_id   u16 LE  board_profile_id_t
 *   10..11  board_variant u16 LE BOARD_VARIANT
 *   12..13  variant_code u16 LE  stable VARIANT_* code (see enum below)
 *   14..15  schema_id    u16 LE  1 = USART/RC-like, 2 = Transpotter
 *   16..19  generation   u32 LE  monotonic, >= 1
 *   20..31  uid          12 bytes MCU unique device ID
 *   32..33  payload_len  u16 LE  canonical schema payload length
 *   34..35  reserved0    u16 LE  must be 0
 *   36..39  payload_crc  u32 LE  CRC32 over payload bytes
 *   40..43  reserved1    u32 LE  must be 0
 *   44..47  header_crc   u32 LE  CRC32 over header bytes 0..43
 *   48..    payload      schema-specific, length payload_len
 *   last 2  commit16     u16 LE  0xA55A, written once after full verification
 *
 * Schema 1 (USART/RC-like) payload:
 *   0..1    i_max_left   i16 LE  fixdt(1,16,4), 0 < value <= machine limit
 *   2..3    i_max_right  i16 LE
 *   4..5    n_max_left   i16 LE
 *   6..7    n_max_right  i16 LE
 *   8       input_count  u8      1..2, must equal the compiled variant count
 *   9       reserved     u8      must be 0
 *   10 + 14*i, i=0..input_count-1:
 *     +0 type1 u8 (0..3), +1 type2 u8 (0..3)
 *     +2 min1 i16 LE, +4 mid1 i16 LE, +6 max1 i16 LE
 *     +8 min2 i16 LE, +10 mid2 i16 LE, +12 max2 i16 LE
 *   payload_len = 10 + 14*input_count (24 or 38)
 *
 * Schema 2 (Transpotter) payload:
 *   0..1    distance_mm  u16 LE  (cm = distance_mm / 10 in 20..260)
 *   payload_len = 2
 *
 * The trailing page area after total_len must be 0xFF. Generation is not
 * tied to boot_counter. A writer never erases the last proven-good copy.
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
#define CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER 2u
#define CONFIG_SNAPSHOT_MAX_INPUTS   2u
#define CONFIG_SNAPSHOT_MAX_PAYLOAD  38u

typedef enum {
  CONFIG_VARIANT_CODE_ADC = 1,
  CONFIG_VARIANT_CODE_USART = 2,
  CONFIG_VARIANT_CODE_NUNCHUK = 3,
  CONFIG_VARIANT_CODE_PPM = 4,
  CONFIG_VARIANT_CODE_PWM = 5,
  CONFIG_VARIANT_CODE_IBUS = 6,
  CONFIG_VARIANT_CODE_HOVERCAR = 7,
  CONFIG_VARIANT_CODE_HOVERBOARD = 8,
  CONFIG_VARIANT_CODE_TRANSPOTTER = 9,
  CONFIG_VARIANT_CODE_SKATEBOARD = 10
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
  uint16_t transpotter_distance_mm;
} config_logical_t;

typedef struct {
  config_binding_t binding;
  uint8_t input_count;
  int32_t i_max_limit;
  int32_t n_max_limit;
  int16_t input_min[CONFIG_SNAPSHOT_MAX_INPUTS];
  int16_t input_max[CONFIG_SNAPSHOT_MAX_INPUTS];
  uint16_t transpotter_min_cm;
  uint16_t transpotter_max_cm;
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
  int8_t active_page;          /* 0/1 or -1 */
} config_selection_t;

/* CRC32 (IEEE, reflected polynomial 0xEDB88320), independent of boot journal. */
uint32_t config_snapshot_crc32(const uint8_t *data, size_t length);

/* Canonical payload length for schema/input_count, or 0 if invalid. */
uint16_t config_snapshot_payload_len(uint8_t schema_id, uint8_t input_count);

/* Validate a logical snapshot against rules/binding. Returns 1 on success. */
int config_snapshot_validate(const config_logical_t *logical, const config_binding_t *binding,
                             const config_snapshot_rules_t *rules);

/* Encode a complete canonical page image (including the commit half-word).
 * Returns total_len or 0 on invalid input. */
uint16_t config_snapshot_encode(const config_logical_t *logical, const config_binding_t *binding,
                                const config_snapshot_rules_t *rules, uint16_t commit,
                                uint8_t *page, size_t page_size);

/* Inspect one complete 2048-byte page image. */
void config_snapshot_inspect_page(const uint8_t page[CONFIG_SNAPSHOT_PAGE_BYTES],
                                  const config_snapshot_rules_t *rules,
                                  config_snapshot_page_t *out);

/* Select the active new-format snapshot from both pages. */
config_selection_status_t config_snapshot_select(const config_snapshot_page_t pages[2],
                                                 const config_snapshot_rules_t *rules,
                                                 config_selection_t *out);

/* ---- Atomic writer and migration ------------------------------------- */

typedef enum {
  CONFIG_IO_OK = 0,
  CONFIG_IO_ERROR,
  CONFIG_IO_POWER_LOST,
  CONFIG_IO_TIMEOUT,
  CONFIG_IO_UNSUPPORTED
} config_io_result_t;

typedef struct {
  void *ctx;
  config_io_result_t (*read)(void *ctx, uint8_t page, uint16_t offset, uint8_t *out, uint16_t length);
  config_io_result_t (*program16)(void *ctx, uint8_t page, uint16_t offset, uint16_t value);
  config_io_result_t (*erase_page)(void *ctx, uint8_t page);
  config_io_result_t (*unlock)(void *ctx);
  void (*lock)(void *ctx);
  int (*power_ok)(void *ctx);
  uint32_t (*now_ms)(void *ctx);
} config_flash_backend_t;

typedef struct {
  int explicit_command;
  int power_stable;
  int disarmed;
  int hardware_inhibited;
  int control_stopped;
  int flash_exclusive;
  int service_mode;            /* allow provisioning empty pages */
  uint32_t deadline_ms;
} config_save_permissions_t;

typedef enum {
  CONFIG_SAVE_OK = 0,
  CONFIG_SAVE_NO_CHANGE,
  CONFIG_SAVE_REFUSED,
  CONFIG_SAVE_IO_ERROR,
  CONFIG_SAVE_UNCERTAIN
} config_save_result_t;

typedef struct {
  config_save_result_t result;
  uint8_t target_page;
  uint8_t source_page;
  uint32_t generation;
  uint8_t commit_attempted;
  uint8_t committed;
  uint32_t erase_count;
  uint32_t program_count;
} config_save_report_t;

typedef struct {
  config_save_result_t result;
  uint8_t source_page;
  uint8_t target_page;
  uint32_t source_hash;
  uint32_t target_hash;
  uint32_t generation;
  uint8_t source_preserved;
  uint8_t target_valid;
} config_migration_report_t;

typedef struct {
  config_save_result_t result;
  uint8_t active_page;
  uint8_t discarded_page;
  uint32_t active_hash;
  uint8_t active_preserved;
} config_discard_report_t;

/* Explicit atomic save of a changed configuration snapshot. */
config_save_result_t config_snapshot_save(const config_flash_backend_t *io,
                                          const config_snapshot_rules_t *rules,
                                          const config_logical_t *logical,
                                          const config_save_permissions_t *perm,
                                          config_save_report_t *report);

/* Write a new-format snapshot to a free target page while preserving legacy
 * source_page. The caller has already validated the legacy source. */
config_save_result_t config_snapshot_migrate_legacy(const config_flash_backend_t *io,
                                                    const config_snapshot_rules_t *rules,
                                                    const config_logical_t *logical,
                                                    const config_save_permissions_t *perm,
                                                    uint8_t source_page, uint8_t target_page,
                                                    config_migration_report_t *report);

/* Service-only completion: verify target new snapshot and source hash, erase
 * the legacy source page, verify target remains valid. */
config_save_result_t config_snapshot_migration_complete(const config_flash_backend_t *io,
                                                        const config_snapshot_rules_t *rules,
                                                        const config_save_permissions_t *perm,
                                                        uint8_t source_page, uint8_t target_page,
                                                        uint32_t expected_source_hash,
                                                        config_migration_report_t *report);

/* Service-only rollback: verify source hash and target snapshot, erase the
 * new target page, verify source is unchanged. */
config_save_result_t config_snapshot_migration_rollback(const config_flash_backend_t *io,
                                                        const config_snapshot_rules_t *rules,
                                                        const config_save_permissions_t *perm,
                                                        uint8_t source_page, uint8_t target_page,
                                                        uint32_t expected_source_hash,
                                                        config_migration_report_t *report);

/* Service-only recovery: with exactly one valid new-format page, erase the
 * other page if it is an uncommitted or partially erased leftover. The valid
 * active page is verified before and after the erase. */
config_save_result_t config_snapshot_service_discard_inactive(const config_flash_backend_t *io,
                                                              const config_snapshot_rules_t *rules,
                                                              const config_save_permissions_t *perm,
                                                              config_discard_report_t *report);

#endif /* CONFIG_SNAPSHOT_H */
