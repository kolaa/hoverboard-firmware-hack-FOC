/*
 * B3: runtime legacy configuration store, Transpotter key 1337 / distance.
 * The USART key/input schema must not be applied to this variant.
 */
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "config.h"
#include "config_store.h"

#define PAGE0_ADDR 0x08010000u
#define PAGE1_ADDR 0x08020000u
#define PAGE_BYTES 2048u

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

static void fresh(int valid_page, uint16_t virt, uint16_t value) {
  (void)host_flash_map();
  memset((void *)(uintptr_t)PAGE0_ADDR, 0xFF, PAGE_BYTES);
  memset((void *)(uintptr_t)PAGE1_ADDR, 0xFF, PAGE_BYTES);
  if (valid_page >= 0) {
    put16(valid_page, 0u, 0x0000u);
    put_slot(valid_page, 0, value, virt);
  }
}

static void test_distance(void) {
  for (int dir = 0; dir < 2; dir++) {
    fresh(dir, 1337u, 1000u);
    uint16_t distance = 0;
    expect(config_store_load() == 1 && config_store_status() == CONFIG_STORE_STATUS_LEGACY_CANDIDATE,
           "key 1337 distance page is a candidate");
    expect(config_store_get_transpotter_distance(&distance) == 1 && distance == 1000u,
           "stored distance in mm is extracted");
    uint16_t v = 0;
    expect(config_store_debug_value(1337u, &v) == 1 && v == 1000u,
           "debug read exposes the Transpotter distance");
    expect(config_store_debug_value(1000u, &v) == 0,
           "USART key 1000 is not exposed to Transpotter");
    expect(config_store_arm_allowed() == 1, "valid legacy Transpotter calibration is usable");
    expect(config_store_save_legacy() == 0, "Transpotter save is rejected");
    expect(host_flash_unlock_attempts() == 0 && host_flash_lock_attempts() == 0 &&
           host_flash_erase_attempts() == 0 && host_flash_program_attempts() == 0,
           "Transpotter load/debug/save perform no Flash write/unlock");
  }
}

static void test_limits(void) {
  static const struct { uint16_t mm; int valid; } cases[] = {
    { 199u, 0 }, { 200u, 1 }, { 1000u, 1 }, { 2609u, 1 }, { 2610u, 0 }
  };
  for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
    fresh(0, 1337u, cases[i].mm);
    int loaded = config_store_load();
    uint16_t distance = 0;
    char what[80];
    snprintf(what, sizeof(what), "distance %u mm is %s", (unsigned)cases[i].mm,
             cases[i].valid ? "accepted" : "rejected");
    expect((loaded == 1) == (cases[i].valid != 0), what);
    if (cases[i].valid) {
      expect(config_store_get_transpotter_distance(&distance) == 1 && distance == cases[i].mm,
             "accepted distance is returned unchanged");
    } else {
      expect(config_store_status() == CONFIG_STORE_STATUS_INVALID &&
             config_store_get_transpotter_distance(&distance) == 0,
             "out-of-range distance yields no snapshot");
    }
  }
}

static void test_empty_and_ambiguous(void) {
  uint16_t distance = 0;
  fresh(-1, 1337u, 0u);
  expect(config_store_load() == 1 && config_store_status() == CONFIG_STORE_STATUS_EMPTY,
         "empty pages are EMPTY for Transpotter");
  expect(config_store_get_transpotter_distance(&distance) == 0,
         "empty pages yield no stored distance");
  expect(config_store_save_legacy() == 0 && host_flash_erase_attempts() == 0 &&
         host_flash_program_attempts() == 0,
         "empty Transpotter startup does not format");

  /* A USART-shaped page is an address conflict for the Transpotter schema. */
  fresh(0, 1000u, (uint16_t)FLASH_WRITE_KEY);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_AMBIGUOUS,
         "USART virtual addresses are rejected for Transpotter");

  /* VALID with no slot: no complete distance field. */
  fresh(-1, 1337u, 0u);
  put16(0, 0u, 0x0000u);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_INVALID,
         "VALID page without the distance field is invalid");

  /* Two VALID pages. */
  fresh(0, 1337u, 1000u);
  put16(1, 0u, 0x0000u);
  put_slot(1, 0, 1200u, 1337u);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_AMBIGUOUS,
         "two VALID Transpotter pages are ambiguous");
  expect(host_flash_unlock_attempts() == 0 && host_flash_erase_attempts() == 0 &&
         host_flash_program_attempts() == 0,
         "no write/unlock in empty/ambiguous Transpotter paths");
}

int main(void) {
  test_distance();
  test_limits();
  test_empty_and_ambiguous();
  printf(failures ? "config store transpotter: %d failure(s)\n" : "config store transpotter: all tests passed\n", failures);
  return failures ? 1 : 0;
}
