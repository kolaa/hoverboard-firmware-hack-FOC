/*
 * B3: legacy calibration preservation for an existing non-USART variant
 * (ADC) and for a DUAL_INPUTS build with two input groups.
 */
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "config.h"
#include "config_store.h"

#define PAGE0_ADDR 0x08010000u
#define PAGE1_ADDR 0x08020000u
#define PAGE_BYTES 2048u
#define VIRT_COUNT 19u

int host_flash_map(void);
int host_flash_unlock_attempts(void);
int host_flash_lock_attempts(void);
int host_flash_erase_attempts(void);
int host_flash_program_attempts(void);

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

static void put16(int page, uint32_t off, uint16_t value) {
  volatile uint8_t *p = (volatile uint8_t *)(uintptr_t)(page ? PAGE1_ADDR : PAGE0_ADDR);
  p[off] = (uint8_t)(value & 0xFFu);
  p[off + 1u] = (uint8_t)(value >> 8);
}

static void put_slot(int page, int slot, uint16_t data, uint16_t virt) {
  uint32_t off = 4u + (uint32_t)slot * 4u;
  put16(page, off, data);
  put16(page, off + 2u, virt);
}

static void write_valid_page(int page) {
  uint16_t val[VIRT_COUNT];
  uint8_t present[VIRT_COUNT];
  memset(val, 0, sizeof(val));
  memset(present, 0, sizeof(present));
#if defined(VARIANT_ADC)
  const int16_t raw_min = 0;
  const int16_t raw_mid = 2048;
  const int16_t raw_max = 4095;
#else
  const int16_t raw_min = -1000;
  const int16_t raw_mid = 0;
  const int16_t raw_max = 1000;
#endif
  val[0] = (uint16_t)FLASH_WRITE_KEY;
  val[1] = 12000u;
  val[2] = 16000u;
  present[0] = present[1] = present[2] = 1;
  for (unsigned in = 0; in < INPUTS_NR; in++) {
    unsigned b = 3u + 8u * in;
    val[b + 0] = 2u;
    val[b + 1] = (uint16_t)raw_min;
    val[b + 2] = (uint16_t)raw_mid;
    val[b + 3] = (uint16_t)raw_max;
    val[b + 4] = 1u;
    val[b + 5] = (uint16_t)raw_min;
    val[b + 6] = 0u;
    val[b + 7] = (uint16_t)raw_max;
    for (unsigned j = 0; j < 8u; j++) present[b + j] = 1;
  }
  memset((void *)(uintptr_t)(page ? PAGE1_ADDR : PAGE0_ADDR), 0xFF, PAGE_BYTES);
  put16(page, 0u, 0x0000u);
  int slot = 0;
  for (unsigned i = 0; i < VIRT_COUNT; i++) {
    if (present[i]) put_slot(page, slot++, val[i], (uint16_t)(1000u + i));
  }
}

static void test_valid_candidate(void) {
  (void)host_flash_map();
  memset((void *)(uintptr_t)PAGE0_ADDR, 0xFF, PAGE_BYTES);
  memset((void *)(uintptr_t)PAGE1_ADDR, 0xFF, PAGE_BYTES);
  write_valid_page(0);
  config_usart_snapshot_t snap;
  expect(config_store_load() == 1 && config_store_status() == CONFIG_STORE_STATUS_LEGACY_CANDIDATE,
         "valid legacy page is a candidate for the existing variant");
  expect(config_store_get_usart_snapshot(&snap) == 1, "validated snapshot is available");
  expect(snap.input_count == INPUTS_NR, "snapshot has the compiled number of input groups");
  expect(snap.write_key == (uint16_t)FLASH_WRITE_KEY, "variant-specific key matches");
  expect(snap.i_max == 12000 && snap.n_max == 16000, "motor limits are preserved");
  for (unsigned in = 0; in < INPUTS_NR; in++) {
    expect(snap.input_typ[in][0] == 2 && snap.input_typ[in][1] == 1,
           "both channels of every input group are preserved");
  }
#if defined(VARIANT_USART)
  expect(config_store_arm_allowed() == 0, "USART still requires service-confirmed calibration");
#else
  expect(config_store_arm_allowed() == 1, "existing variant keeps its validated legacy calibration");
#endif
  expect(config_store_save_legacy() == 0, "save is rejected");
  expect(host_flash_unlock_attempts() == 0 && host_flash_lock_attempts() == 0 &&
         host_flash_erase_attempts() == 0 && host_flash_program_attempts() == 0,
         "no Flash write/unlock occurs");
}

static void test_empty(void) {
  (void)host_flash_map();
  memset((void *)(uintptr_t)PAGE0_ADDR, 0xFF, PAGE_BYTES);
  memset((void *)(uintptr_t)PAGE1_ADDR, 0xFF, PAGE_BYTES);
  expect(config_store_load() == 1 && config_store_status() == CONFIG_STORE_STATUS_EMPTY,
         "two erased pages are empty");
#if defined(VARIANT_USART)
  expect(config_store_arm_allowed() == 0, "empty USART pages do not authorize ARM");
#else
  expect(config_store_arm_allowed() == 1, "existing variant keeps config.h defaults on empty pages");
#endif
  expect(host_flash_unlock_attempts() == 0 && host_flash_erase_attempts() == 0 &&
         host_flash_program_attempts() == 0, "empty startup does not format");
}

int main(void) {
  test_valid_candidate();
  test_empty();
  printf(failures ? "config store variant: %d failure(s)\n" : "config store variant: all tests passed\n", failures);
  return failures ? 1 : 0;
}
