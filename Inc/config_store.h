/*
 * ARM-12.3 T0.1: read-only USART configuration store.
 */
#ifndef CONFIG_STORE_H
#define CONFIG_STORE_H

#include <stdint.h>
#include "config_snapshot.h"

#define CONFIG_STORE_MAX_INPUTS CONFIG_SNAPSHOT_MAX_INPUTS

typedef struct {
  uint8_t input_count;
  int16_t i_max_left;
  int16_t i_max_right;
  int16_t n_max_left;
  int16_t n_max_right;
  uint8_t input_typ[CONFIG_STORE_MAX_INPUTS][2];
  int16_t input_min[CONFIG_STORE_MAX_INPUTS][2];
  int16_t input_mid[CONFIG_STORE_MAX_INPUTS][2];
  int16_t input_max[CONFIG_STORE_MAX_INPUTS][2];
} config_usart_snapshot_t;

typedef enum {
  CONFIG_STORE_STATUS_UNINITIALIZED = 0,
  CONFIG_STORE_STATUS_EMPTY,
  CONFIG_STORE_STATUS_NEW_VALID,
  CONFIG_STORE_STATUS_INTERRUPTED,
  CONFIG_STORE_STATUS_INVALID
} config_store_status_t;

int config_store_load(void);
config_store_status_t config_store_status(void);
const char *config_store_status_name(config_store_status_t status);
int config_store_arm_allowed(void);
int config_store_get_usart_snapshot(config_usart_snapshot_t *out);

#endif /* CONFIG_STORE_H */
