#include "config_store.h"
#include "config_flash_read.h"
#include "config.h"

#include <string.h>

static config_store_status_t status = CONFIG_STORE_STATUS_UNINITIALIZED;
static config_inspection_t inspection;
static config_usart_snapshot_t usart_snapshot;
static uint16_t transpotter_distance;
static uint8_t have_usart_snapshot;
static uint8_t have_transpotter_distance;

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

  if (!get_raw(insp, rules->n_max_virt, &raw)) return 0;
  int32_t n_max = (int32_t)(int16_t)raw;
  if (n_max <= 0 || n_max > rules->n_max_limit) return 0;
  tmp.n_max = (int16_t)n_max;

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
  transpotter_distance = 0u;
  have_usart_snapshot = 0u;
  have_transpotter_distance = 0u;

#if defined(VARIANT_HOVERBOARD)
  status = CONFIG_STORE_STATUS_EMPTY;
  return 1;
#else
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
    case CONFIG_STORE_STATUS_AMBIGUOUS:        return "AMBIGUOUS";
    case CONFIG_STORE_STATUS_INVALID:          return "INVALID";
    default:                                   return "UNKNOWN";
  }
}

int config_store_arm_allowed(void) {
#if defined(VARIANT_USART)
  /* The legacy format has no group integrity proof. Both new USART targets
   * require a service-confirmed calibration before ARM; B3 has no confirmed
   * format yet, so even a plausible legacy candidate stays inhibited. */
  return 0;
#else
  return (status == CONFIG_STORE_STATUS_EMPTY ||
          status == CONFIG_STORE_STATUS_LEGACY_CANDIDATE) ? 1 : 0;
#endif
}

int config_store_get_usart_snapshot(config_usart_snapshot_t *out) {
  if (!out || status != CONFIG_STORE_STATUS_LEGACY_CANDIDATE || !have_usart_snapshot) return 0;
  *out = usart_snapshot;
  return 1;
}

int config_store_get_transpotter_distance(uint16_t *distance_mm) {
  if (!distance_mm || status != CONFIG_STORE_STATUS_LEGACY_CANDIDATE ||
      !have_transpotter_distance) return 0;
  *distance_mm = transpotter_distance;
  return 1;
}

int config_store_debug_value(uint16_t virt, uint16_t *value) {
  if (!value || status != CONFIG_STORE_STATUS_LEGACY_CANDIDATE) return 0;
  return config_store_lookup(&inspection, virt, value);
}

int config_store_save_legacy(void) {
  /* B3 is read-only: no unlock, erase, program or format is permitted. */
  return 0;
}
