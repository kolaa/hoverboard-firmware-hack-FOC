#include "config_store.h"
#include "config_flash_read.h"
#include "board_profile.h"
#include "config.h"

#include <string.h>

static config_store_status_t status = CONFIG_STORE_STATUS_UNINITIALIZED;
static config_snapshot_rules_t snapshot_rules;
static uint8_t snapshot_pages[2][CONFIG_SNAPSHOT_PAGE_BYTES];
static config_usart_snapshot_t usart_snapshot;
static uint8_t have_usart_snapshot;

static void build_snapshot_rules(void) {
  memset(&snapshot_rules, 0, sizeof(snapshot_rules));
  const board_profile_t *profile = board_profile_get();
  snapshot_rules.binding.profile_id = profile ? (uint16_t)profile->id : 0u;
  snapshot_rules.binding.board_variant = (uint16_t)BOARD_VARIANT;
  snapshot_rules.binding.variant_code = CONFIG_VARIANT_CODE_USART;
  snapshot_rules.binding.schema_id = CONFIG_SNAPSHOT_SCHEMA_USART;
  config_flash_read_uid(snapshot_rules.binding.uid);
  snapshot_rules.input_count = (uint8_t)INPUTS_NR;
  snapshot_rules.i_max_limit = (int32_t)((I_MOT_MAX * A2BIT_CONV) << 4);
  snapshot_rules.n_max_limit = (int32_t)(N_MOT_MAX << 4);
  for (uint8_t i = 0; i < CONFIG_SNAPSHOT_MAX_INPUTS; i++) {
    snapshot_rules.input_min[i] = -1000;
    snapshot_rules.input_max[i] = 1000;
  }
}

static int read_snapshot_pages(void) {
  for (uint8_t p = 0u; p < 2u; p++) {
    uint32_t base = (p == 0u) ? BOARD_EEPROM_PAGE0 : BOARD_EEPROM_PAGE1;
    for (uint16_t off = 0u; off < CONFIG_SNAPSHOT_PAGE_BYTES; off += 2u) {
      uint16_t w = 0;
      if (config_flash_read_word(NULL, base + off, &w) != 0) return 0;
      snapshot_pages[p][off] = (uint8_t)(w & 0xFFu);
      snapshot_pages[p][off + 1u] = (uint8_t)(w >> 8);
    }
  }
  return 1;
}

static void fill_usart_snapshot(const config_logical_t *l) {
  memset(&usart_snapshot, 0, sizeof(usart_snapshot));
  usart_snapshot.input_count = l->input_count;
  usart_snapshot.i_max_left = l->i_max_left;
  usart_snapshot.i_max_right = l->i_max_right;
  usart_snapshot.n_max_left = l->n_max_left;
  usart_snapshot.n_max_right = l->n_max_right;
  for (uint8_t i = 0; i < l->input_count && i < CONFIG_STORE_MAX_INPUTS; i++) {
    for (int ch = 0; ch < 2; ch++) {
      usart_snapshot.input_typ[i][ch] = l->input_typ[i][ch];
      usart_snapshot.input_min[i][ch] = l->input_min[i][ch];
      usart_snapshot.input_mid[i][ch] = l->input_mid[i][ch];
      usart_snapshot.input_max[i][ch] = l->input_max[i][ch];
    }
  }
  have_usart_snapshot = 1u;
}

int config_store_load(void) {
  memset(&snapshot_rules, 0, sizeof(snapshot_rules));
  memset(&usart_snapshot, 0, sizeof(usart_snapshot));
  have_usart_snapshot = 0u;
  build_snapshot_rules();
  if (!read_snapshot_pages()) {
    status = CONFIG_STORE_STATUS_INVALID;
    return 0;
  }
  config_snapshot_page_t pages[2];
  for (uint8_t p = 0u; p < 2u; p++) {
    config_snapshot_inspect_page(snapshot_pages[p], &snapshot_rules, &pages[p]);
  }
  config_selection_t sel;
  config_selection_status_t ss = config_snapshot_select(pages, &snapshot_rules, &sel);
  if (ss == CONFIG_SELECT_EMPTY) {
    status = CONFIG_STORE_STATUS_EMPTY;
    return 1;
  }
  if (ss == CONFIG_SELECT_VALID || ss == CONFIG_SELECT_INTERRUPTED) {
    fill_usart_snapshot(&sel.active);
    status = (ss == CONFIG_SELECT_VALID) ? CONFIG_STORE_STATUS_NEW_VALID
                                         : CONFIG_STORE_STATUS_INTERRUPTED;
    return 1;
  }
  status = CONFIG_STORE_STATUS_INVALID;
  return 0;
}

config_store_status_t config_store_status(void) {
  return status;
}

const char *config_store_status_name(config_store_status_t s) {
  switch (s) {
    case CONFIG_STORE_STATUS_UNINITIALIZED: return "UNINITIALIZED";
    case CONFIG_STORE_STATUS_EMPTY:         return "EMPTY";
    case CONFIG_STORE_STATUS_NEW_VALID:     return "NEW_VALID";
    case CONFIG_STORE_STATUS_INTERRUPTED:   return "INTERRUPTED";
    case CONFIG_STORE_STATUS_INVALID:       return "INVALID";
    default:                                return "UNKNOWN";
  }
}

int config_store_arm_allowed(void) {
  return status == CONFIG_STORE_STATUS_NEW_VALID;
}

int config_store_get_usart_snapshot(config_usart_snapshot_t *out) {
  if (!out || !have_usart_snapshot) return 0;
  if (status != CONFIG_STORE_STATUS_NEW_VALID &&
      status != CONFIG_STORE_STATUS_INTERRUPTED) return 0;
  *out = usart_snapshot;
  return 1;
}
