/*
 * B3: positive preservation test for the HOVERCAR type-1 defaults
 * (PRI_INPUT1 1,1000,0,2500 / PRI_INPUT2 1,500,0,2200). Type 1 does not use
 * mid, so the legacy loader must not reject these values.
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

int main(void) {
  uint16_t val[VIRT_COUNT];
  uint8_t present[VIRT_COUNT];
  memset(val, 0, sizeof(val));
  memset(present, 0, sizeof(present));
  val[0] = (uint16_t)FLASH_WRITE_KEY;
  val[1] = 12000u;
  val[2] = 16000u;
  present[0] = present[1] = present[2] = 1;
  /* Primary input group: HOVERCAR pedals (ADC raw range 0..4095). */
  val[3] = 1u; val[4] = 1000u; val[5] = 0u; val[6] = 2500u;
  val[7] = 1u; val[8] = 500u;  val[9] = 0u; val[10] = 2200u;
  for (unsigned j = 3u; j <= 10u; j++) present[j] = 1;
  /* Auxiliary input group: sideboard serial range -1000..1000. */
  val[11] = 2u; val[12] = (uint16_t)(int16_t)-1000; val[13] = 0u; val[14] = 1000u;
  val[15] = 2u; val[16] = (uint16_t)(int16_t)-1000; val[17] = 0u; val[18] = 1000u;
  for (unsigned j = 11u; j <= 18u; j++) present[j] = 1;

  (void)host_flash_map();
  memset((void *)(uintptr_t)PAGE0_ADDR, 0xFF, PAGE_BYTES);
  memset((void *)(uintptr_t)PAGE1_ADDR, 0xFF, PAGE_BYTES);
  put16(0, 0u, 0x0000u);
  int slot = 0;
  for (unsigned i = 0; i < VIRT_COUNT; i++) {
    if (present[i]) put_slot(0, slot++, val[i], (uint16_t)(1000u + i));
  }

  config_usart_snapshot_t snap;
  expect(config_store_load() == 1 && config_store_status() == CONFIG_STORE_STATUS_LEGACY_CANDIDATE,
         "HOVERCAR type-1 defaults are accepted as a legacy candidate");
  expect(config_store_get_usart_snapshot(&snap) == 1 && snap.input_count == 2u,
         "HOVERCAR snapshot contains both input groups");
  expect(snap.input_typ[0][0] == 1u && snap.input_min[0][0] == 1000 &&
         snap.input_mid[0][0] == 0 && snap.input_max[0][0] == 2500,
         "HOVERCAR brake pedal limits are preserved");
  expect(snap.input_typ[0][1] == 1u && snap.input_min[0][1] == 500 &&
         snap.input_mid[0][1] == 0 && snap.input_max[0][1] == 2200,
         "HOVERCAR accel pedal limits are preserved");
  expect(snap.input_min[1][0] == -1000 && snap.input_max[1][0] == 1000,
         "HOVERCAR auxiliary group is preserved");
  expect(config_store_arm_allowed() == 1, "existing HOVERCAR variant keeps its calibration");
  expect(config_store_save_legacy() == 0, "save is rejected");
  expect(host_flash_unlock_attempts() == 0 && host_flash_lock_attempts() == 0 &&
         host_flash_erase_attempts() == 0 && host_flash_program_attempts() == 0,
         "HOVERCAR load/debug/save perform no Flash write/unlock");

  printf(failures ? "config store hovercar: %d failure(s)\n" : "config store hovercar: all tests passed\n", failures);
  return failures ? 1 : 0;
}
