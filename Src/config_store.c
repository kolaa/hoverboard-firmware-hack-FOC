#include "config_store.h"
#include "config_snapshot.h"
#include "config_flash_read.h"
#include "board_profile.h"
#include "config.h"

#include <string.h>

static config_store_status_t status = CONFIG_STORE_STATUS_UNINITIALIZED;
static config_inspection_t inspection;
static config_usart_snapshot_t usart_snapshot;
static uint16_t transpotter_distance;
static uint8_t have_usart_snapshot;
static uint8_t have_transpotter_distance;
static config_logical_t new_logical;
static uint8_t have_new_logical;
#if !defined(VARIANT_HOVERBOARD)
static uint8_t snapshot_pages[2][CONFIG_INSPECTOR_PAGE_BYTES];
#endif

#if defined(VARIANT_TRANSPOTTER)
const uint16_t VirtAddVarTab[CONFIG_INSPECTOR_MAX_VARS] = { 1337u };
#define CONFIG_LEGACY_ALLOWED_COUNT 1u
#elif defined(VARIANT_HOVERBOARD)
const uint16_t VirtAddVarTab[CONFIG_INSPECTOR_MAX_VARS] = { 1000u };
#define CONFIG_LEGACY_ALLOWED_COUNT 0u
#else
const uint16_t VirtAddVarTab[CONFIG_INSPECTOR_MAX_VARS] = {
  1000u, 1001u, 1002u, 1003u, 1004u, 1005u, 1006u, 1007u, 1008u, 1009u,
  1010u, 1011u, 1012u, 1013u, 1014u, 1015u, 1016u, 1017u, 1018u
};
#define CONFIG_LEGACY_ALLOWED_COUNT ((uint8_t)(3u + 8u * INPUTS_NR))
#endif

static int get_raw(const config_inspection_t *insp, uint16_t virt, uint16_t *raw) {
  return config_store_lookup(insp, virt, raw);
}

#if !defined(VARIANT_HOVERBOARD)
static uint16_t variant_code(void) {
#if defined(VARIANT_ADC)
  return CONFIG_VARIANT_CODE_ADC;
#elif defined(VARIANT_USART)
  return CONFIG_VARIANT_CODE_USART;
#elif defined(VARIANT_NUNCHUK)
  return CONFIG_VARIANT_CODE_NUNCHUK;
#elif defined(VARIANT_PPM)
  return CONFIG_VARIANT_CODE_PPM;
#elif defined(VARIANT_PWM)
  return CONFIG_VARIANT_CODE_PWM;
#elif defined(VARIANT_IBUS)
  return CONFIG_VARIANT_CODE_IBUS;
#elif defined(VARIANT_HOVERCAR)
  return CONFIG_VARIANT_CODE_HOVERCAR;
#elif defined(VARIANT_HOVERBOARD)
  return CONFIG_VARIANT_CODE_HOVERBOARD;
#elif defined(VARIANT_TRANSPOTTER)
  return CONFIG_VARIANT_CODE_TRANSPOTTER;
#elif defined(VARIANT_SKATEBOARD)
  return CONFIG_VARIANT_CODE_SKATEBOARD;
#else
  return 0u;
#endif
}

static void build_snapshot_rules(config_snapshot_rules_t *rules) {
  memset(rules, 0, sizeof(*rules));
  const board_profile_t *profile = board_profile_get();
  rules->binding.profile_id = profile ? (uint16_t)profile->id : 0u;
  rules->binding.board_variant = (uint16_t)BOARD_VARIANT;
  rules->binding.variant_code = variant_code();
#if defined(VARIANT_TRANSPOTTER)
  rules->binding.schema_id = CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER;
#else
  rules->binding.schema_id = CONFIG_SNAPSHOT_SCHEMA_USART;
#endif
  config_flash_read_uid(rules->binding.uid);
  rules->input_count = (uint8_t)INPUTS_NR;
  rules->i_max_limit = (int32_t)((I_MOT_MAX * A2BIT_CONV) << 4);
  rules->n_max_limit = (int32_t)(N_MOT_MAX << 4);
  for (uint8_t i = 0; i < CONFIG_SNAPSHOT_MAX_INPUTS; i++) {
    rules->input_min[i] = -1000;
    rules->input_max[i] = 1000;
  }
#if defined(CONTROL_ADC)
  rules->input_min[0] = 0;
  rules->input_max[0] = 4095;
#elif defined(VARIANT_NUNCHUK)
  rules->input_min[0] = -1024;
  rules->input_max[0] = 1024;
#else
  rules->input_min[0] = -1000;
  rules->input_max[0] = 1000;
#endif
  rules->transpotter_min_cm = 20u;
  rules->transpotter_max_cm = 260u;
}

static int read_snapshot_pages(void) {
  for (uint8_t p = 0u; p < 2u; p++) {
    uint32_t base = (p == 0u) ? CONFIG_INSPECTOR_PAGE0_ADDR : CONFIG_INSPECTOR_PAGE1_ADDR;
    for (uint16_t off = 0u; off < CONFIG_INSPECTOR_PAGE_BYTES; off += 2u) {
      uint16_t w = 0;
      if (config_flash_read_word(NULL, base + off, &w) != 0) return 0;
      snapshot_pages[p][off] = (uint8_t)(w & 0xFFu);
      snapshot_pages[p][off + 1u] = (uint8_t)(w >> 8);
    }
  }
  return 1;
}

static int new_format_specific(const uint8_t *page, const config_snapshot_page_t *p) {
  if (p->state == CONFIG_SNAP_PAGE_VALID || p->state == CONFIG_SNAP_PAGE_INCOMPLETE) return 1;
  if (p->state == CONFIG_SNAP_PAGE_CORRUPT && p->error != CONFIG_SNAP_ERR_MAGIC) return 1;
  uint16_t header = (uint16_t)(page[0] | ((uint16_t)page[1] << 8));
  return header == (uint16_t)CONFIG_SNAPSHOT_MAGIC;
}

static void fill_usart_snapshot_from_new(const config_logical_t *l) {
  memset(&usart_snapshot, 0, sizeof(usart_snapshot));
  usart_snapshot.input_count = l->input_count;
  usart_snapshot.write_key = (uint16_t)FLASH_WRITE_KEY;
  usart_snapshot.i_max = l->i_max_left;
  usart_snapshot.n_max = l->n_max_left;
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
#endif

static int input_range_ok(uint8_t type, int16_t min, int16_t mid, int16_t max,
                          int16_t range_min, int16_t range_max) {
  if (range_min >= range_max) return 0;
  if (min < range_min || min > range_max) return 0;
  if (mid < range_min || mid > range_max) return 0;
  if (max < range_min || max > range_max) return 0;
  if (min >= max) return 0;
  /* Type 1 (normal pot) does not use mid; only type 2 (middle-resting)
   * requires mid to lie strictly between the endpoints. */
  if (type == 2u && !(min < mid && mid < max)) return 0;
  return 1;
}

int config_store_validate_usart(const config_inspection_t *insp,
                                const config_usart_rules_t *rules,
                                config_usart_snapshot_t *out) {
  if (!insp || !rules || !out) return 0;
  if (rules->input_count == 0u || rules->input_count > CONFIG_STORE_MAX_INPUTS) return 0;
  if (rules->i_max_limit <= 0 || rules->n_max_limit <= 0) return 0;

  config_usart_snapshot_t tmp;
  memset(&tmp, 0, sizeof(tmp));
  uint16_t raw = 0;

  if (!get_raw(insp, rules->write_key_virt, &raw) ||
      raw != rules->expected_write_key) return 0;
  tmp.write_key = raw;

  if (!get_raw(insp, rules->i_max_virt, &raw)) return 0;
  int32_t i_max = (int32_t)(int16_t)raw;
  if (i_max <= 0 || i_max > rules->i_max_limit) return 0;
  tmp.i_max = (int16_t)i_max;
  tmp.i_max_left = (int16_t)i_max;
  tmp.i_max_right = (int16_t)i_max;

  if (!get_raw(insp, rules->n_max_virt, &raw)) return 0;
  int32_t n_max = (int32_t)(int16_t)raw;
  if (n_max <= 0 || n_max > rules->n_max_limit) return 0;
  tmp.n_max = (int16_t)n_max;
  tmp.n_max_left = (int16_t)n_max;
  tmp.n_max_right = (int16_t)n_max;

  tmp.input_count = rules->input_count;
  for (uint8_t i = 0; i < rules->input_count; i++) {
    uint16_t base = (uint16_t)(rules->input_base_virt + 8u * i);
    uint16_t type_raw[2];
    int16_t min[2], mid[2], max[2];

    if (!get_raw(insp, (uint16_t)(base + 0u), &type_raw[0]) ||
        !get_raw(insp, (uint16_t)(base + 1u), &raw)) return 0;
    min[0] = (int16_t)raw;
    if (!get_raw(insp, (uint16_t)(base + 2u), &raw)) return 0;
    mid[0] = (int16_t)raw;
    if (!get_raw(insp, (uint16_t)(base + 3u), &raw)) return 0;
    max[0] = (int16_t)raw;

    if (!get_raw(insp, (uint16_t)(base + 4u), &type_raw[1]) ||
        !get_raw(insp, (uint16_t)(base + 5u), &raw)) return 0;
    min[1] = (int16_t)raw;
    if (!get_raw(insp, (uint16_t)(base + 6u), &raw)) return 0;
    mid[1] = (int16_t)raw;
    if (!get_raw(insp, (uint16_t)(base + 7u), &raw)) return 0;
    max[1] = (int16_t)raw;

    /* Validate the raw unsigned type before narrowing to uint8_t. */
    if (type_raw[0] > 3u || type_raw[1] > 3u) return 0;
    if (!input_range_ok((uint8_t)type_raw[0], min[0], mid[0], max[0],
                        rules->input_min[i], rules->input_max[i])) return 0;
    if (!input_range_ok((uint8_t)type_raw[1], min[1], mid[1], max[1],
                        rules->input_min[i], rules->input_max[i])) return 0;

    tmp.input_typ[i][0] = (uint8_t)type_raw[0];
    tmp.input_typ[i][1] = (uint8_t)type_raw[1];
    tmp.input_min[i][0] = min[0];
    tmp.input_min[i][1] = min[1];
    tmp.input_mid[i][0] = mid[0];
    tmp.input_mid[i][1] = mid[1];
    tmp.input_max[i][0] = max[0];
    tmp.input_max[i][1] = max[1];
  }

  *out = tmp;
  return 1;
}

int config_store_validate_transpotter(const config_inspection_t *insp,
                                      const config_transpotter_rules_t *rules,
                                      uint16_t *distance_mm) {
  if (!insp || !rules || !distance_mm) return 0;
  uint16_t raw = 0;
  if (!get_raw(insp, rules->distance_virt, &raw)) return 0;
  uint32_t cm = (uint32_t)raw / 10u;
  if (cm < rules->min_cm || cm > rules->max_cm) return 0;
  *distance_mm = raw;
  return 1;
}

int config_store_load(void) {
  memset(&inspection, 0, sizeof(inspection));
  memset(&usart_snapshot, 0, sizeof(usart_snapshot));
  memset(&new_logical, 0, sizeof(new_logical));
  transpotter_distance = 0u;
  have_usart_snapshot = 0u;
  have_transpotter_distance = 0u;
  have_new_logical = 0u;

#if defined(VARIANT_HOVERBOARD)
  status = CONFIG_STORE_STATUS_EMPTY;
  return 1;
#else
  config_snapshot_rules_t snap_rules;
  build_snapshot_rules(&snap_rules);
  if (!read_snapshot_pages()) {
    status = CONFIG_STORE_STATUS_INVALID;
    return 0;
  }
  config_snapshot_page_t new_pages[2];
  for (uint8_t p = 0u; p < 2u; p++) {
    config_snapshot_inspect_page(snapshot_pages[p], &snap_rules, &new_pages[p]);
  }
  int new_specific0 = new_format_specific(snapshot_pages[0], &new_pages[0]);
  int new_specific1 = new_format_specific(snapshot_pages[1], &new_pages[1]);
  if (new_specific0 || new_specific1) {
    if ((new_specific0 && new_pages[0].state == CONFIG_SNAP_PAGE_CORRUPT) ||
        (new_specific1 && new_pages[1].state == CONFIG_SNAP_PAGE_CORRUPT)) {
      status = CONFIG_STORE_STATUS_INVALID;
      return 0;
    }
    (void)config_store_inspect(config_flash_read_word, NULL, VirtAddVarTab,
                               (uint8_t)CONFIG_LEGACY_ALLOWED_COUNT, &inspection);
    int legacy_valid = 0;
    int legacy_bad = 0;
    for (uint8_t p = 0u; p < 2u; p++) {
      int is_new = (p == 0u) ? new_specific0 : new_specific1;
      if (is_new) continue;
      if (inspection.pages[p].state == CONFIG_PAGE_VALID) legacy_valid = 1;
      else if (inspection.pages[p].state != CONFIG_PAGE_ERASED) legacy_bad = 1;
    }
    if (legacy_valid) {
      /* Legacy and new format on the same pair: service verification only. */
      status = CONFIG_STORE_STATUS_MIGRATION_REQUIRED;
      return 0;
    }
    if (legacy_bad) {
      status = CONFIG_STORE_STATUS_INVALID;
      return 0;
    }
    config_selection_t sel;
    config_selection_status_t ss = config_snapshot_select(new_pages, &snap_rules, &sel);
    if (ss == CONFIG_SELECT_VALID || ss == CONFIG_SELECT_INTERRUPTED) {
      new_logical = sel.active;
      have_new_logical = 1u;
      if (snap_rules.binding.schema_id == CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER) {
        transpotter_distance = new_logical.transpotter_distance_mm;
        have_transpotter_distance = 1u;
      } else {
        fill_usart_snapshot_from_new(&new_logical);
      }
      status = (ss == CONFIG_SELECT_VALID) ? CONFIG_STORE_STATUS_NEW_VALID
                                           : CONFIG_STORE_STATUS_INTERRUPTED;
      return 1;
    }
    status = CONFIG_STORE_STATUS_INVALID;
    return 0;
  }

  config_inspection_status_t s = config_store_inspect(config_flash_read_word, NULL,
                                                      VirtAddVarTab, (uint8_t)CONFIG_LEGACY_ALLOWED_COUNT,
                                                      &inspection);
  if (s == CONFIG_INSPECT_EMPTY) {
    status = CONFIG_STORE_STATUS_EMPTY;
    return 1;
  }
  if (s != CONFIG_INSPECT_LEGACY_CANDIDATE) {
    status = CONFIG_STORE_STATUS_AMBIGUOUS;
    return 0;
  }

#if defined(VARIANT_TRANSPOTTER)
  config_transpotter_rules_t rules;
  rules.distance_virt = 1337u;
  rules.min_cm = 20u;
  rules.max_cm = 260u;
  if (!config_store_validate_transpotter(&inspection, &rules, &transpotter_distance)) {
    status = CONFIG_STORE_STATUS_INVALID;
    return 0;
  }
  have_transpotter_distance = 1u;
  status = CONFIG_STORE_STATUS_LEGACY_CANDIDATE;
  return 1;
#else
  config_usart_rules_t rules;
  rules.write_key_virt = 1000u;
  rules.expected_write_key = (uint16_t)FLASH_WRITE_KEY;
  rules.i_max_virt = 1001u;
  rules.n_max_virt = 1002u;
  rules.input_base_virt = 1003u;
  rules.input_count = (uint8_t)INPUTS_NR;
  rules.i_max_limit = (int32_t)((I_MOT_MAX * A2BIT_CONV) << 4);
  rules.n_max_limit = (int32_t)(N_MOT_MAX << 4);
  /* Per-channel raw envelopes. Primary ADC inputs are 0..4095; Nunchuk is
   * -1024..1024; serial/PPM/PWM/iBUS inputs are -1000..1000. An auxiliary
   * DUAL_INPUTS channel is always a serial/sideboard channel (-1000..1000). */
  for (uint8_t i = 0; i < CONFIG_STORE_MAX_INPUTS; i++) {
    rules.input_min[i] = -1000;
    rules.input_max[i] = 1000;
  }
  #if defined(CONTROL_ADC)
    rules.input_min[0] = 0;
    rules.input_max[0] = 4095;
  #elif defined(VARIANT_NUNCHUK)
    rules.input_min[0] = -1024;
    rules.input_max[0] = 1024;
  #else
    rules.input_min[0] = -1000;
    rules.input_max[0] = 1000;
  #endif
  if (!config_store_validate_usart(&inspection, &rules, &usart_snapshot)) {
    status = CONFIG_STORE_STATUS_INVALID;
    return 0;
  }
  have_usart_snapshot = 1u;
  status = CONFIG_STORE_STATUS_LEGACY_CANDIDATE;
  return 1;
#endif
#endif
}

config_store_status_t config_store_status(void) {
  return status;
}

const char *config_store_status_name(config_store_status_t s) {
  switch (s) {
    case CONFIG_STORE_STATUS_UNINITIALIZED:    return "UNINITIALIZED";
    case CONFIG_STORE_STATUS_EMPTY:            return "EMPTY";
    case CONFIG_STORE_STATUS_LEGACY_CANDIDATE: return "LEGACY_CANDIDATE";
    case CONFIG_STORE_STATUS_NEW_VALID:        return "NEW_VALID";
    case CONFIG_STORE_STATUS_INTERRUPTED:      return "INTERRUPTED";
    case CONFIG_STORE_STATUS_MIGRATION_REQUIRED: return "MIGRATION_REQUIRED";
    case CONFIG_STORE_STATUS_AMBIGUOUS:        return "AMBIGUOUS";
    case CONFIG_STORE_STATUS_INVALID:          return "INVALID";
    default:                                   return "UNKNOWN";
  }
}

int config_store_arm_allowed(void) {
  if (status == CONFIG_STORE_STATUS_NEW_VALID) return 1;
  if (status == CONFIG_STORE_STATUS_LEGACY_CANDIDATE ||
      status == CONFIG_STORE_STATUS_EMPTY) {
#if defined(VARIANT_USART)
    /* Legacy format has no group integrity proof. USART targets require a
     * validated new-format snapshot before ARM. */
    return 0;
#else
    return 1;
#endif
  }
  return 0;
}

int config_store_get_usart_snapshot(config_usart_snapshot_t *out) {
  if (!out || !have_usart_snapshot) return 0;
  if (status != CONFIG_STORE_STATUS_LEGACY_CANDIDATE &&
      status != CONFIG_STORE_STATUS_NEW_VALID &&
      status != CONFIG_STORE_STATUS_INTERRUPTED) return 0;
  *out = usart_snapshot;
  return 1;
}

int config_store_get_transpotter_distance(uint16_t *distance_mm) {
  if (!distance_mm || !have_transpotter_distance) return 0;
  if (status != CONFIG_STORE_STATUS_LEGACY_CANDIDATE &&
      status != CONFIG_STORE_STATUS_NEW_VALID &&
      status != CONFIG_STORE_STATUS_INTERRUPTED) return 0;
  *distance_mm = transpotter_distance;
  return 1;
}

int config_store_debug_value(uint16_t virt, uint16_t *value) {
  if (!value) return 0;
  if (have_new_logical &&
      (status == CONFIG_STORE_STATUS_NEW_VALID || status == CONFIG_STORE_STATUS_INTERRUPTED)) {
    if (new_logical.schema_id == CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER) {
      if (virt != 1337u) return 0;
      *value = new_logical.transpotter_distance_mm;
      return 1;
    }
    if (virt == 1000u) { *value = (uint16_t)FLASH_WRITE_KEY; return 1; }
    if (virt == 1001u) { *value = (uint16_t)new_logical.i_max_left; return 1; }
    if (virt == 1002u) { *value = (uint16_t)new_logical.n_max_left; return 1; }
    for (uint8_t i = 0; i < new_logical.input_count && i < CONFIG_STORE_MAX_INPUTS; i++) {
      uint16_t base = (uint16_t)(3u + 8u * i);
      if (virt == (uint16_t)(base + 0u)) { *value = new_logical.input_typ[i][0]; return 1; }
      if (virt == (uint16_t)(base + 1u)) { *value = (uint16_t)new_logical.input_min[i][0]; return 1; }
      if (virt == (uint16_t)(base + 2u)) { *value = (uint16_t)new_logical.input_mid[i][0]; return 1; }
      if (virt == (uint16_t)(base + 3u)) { *value = (uint16_t)new_logical.input_max[i][0]; return 1; }
      if (virt == (uint16_t)(base + 4u)) { *value = new_logical.input_typ[i][1]; return 1; }
      if (virt == (uint16_t)(base + 5u)) { *value = (uint16_t)new_logical.input_min[i][1]; return 1; }
      if (virt == (uint16_t)(base + 6u)) { *value = (uint16_t)new_logical.input_mid[i][1]; return 1; }
      if (virt == (uint16_t)(base + 7u)) { *value = (uint16_t)new_logical.input_max[i][1]; return 1; }
    }
    return 0;
  }
  if (status != CONFIG_STORE_STATUS_LEGACY_CANDIDATE) return 0;
  return config_store_lookup(&inspection, virt, value);
}

int config_store_save_legacy(void) {
  /* B3 is read-only: no unlock, erase, program or format is permitted. */
  return 0;
}
