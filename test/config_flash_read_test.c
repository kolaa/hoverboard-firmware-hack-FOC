/*
 * B3: direct boundary tests for the firmware read-only Flash adapter.
 * Odd addresses, the gap between pages and addresses past either page must
 * be rejected before any load; only aligned half-words inside the two pages
 * are accepted. No write/unlock call is made.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "config_flash_read.h"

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

static void put16(uint32_t addr, uint16_t value) {
  volatile uint8_t *p = (volatile uint8_t *)(uintptr_t)addr;
  p[0] = (uint8_t)(value & 0xFFu);
  p[1] = (uint8_t)(value >> 8);
}

int main(void) {
  (void)host_flash_map();
  memset((void *)(uintptr_t)PAGE0_ADDR, 0xFF, PAGE_BYTES);
  memset((void *)(uintptr_t)PAGE1_ADDR, 0xFF, PAGE_BYTES);
  put16(PAGE0_ADDR, 0x1234u);
  put16(PAGE0_ADDR + PAGE_BYTES - 2u, 0x5678u);
  put16(PAGE1_ADDR, 0x9ABCu);
  put16(PAGE1_ADDR + PAGE_BYTES - 2u, 0xDEF0u);

  uint16_t v = 0;
  expect(config_flash_read_word(NULL, PAGE0_ADDR, &v) == 0 && v == 0x1234u,
         "page 0 first half-word is readable");
  expect(config_flash_read_word(NULL, PAGE0_ADDR + PAGE_BYTES - 2u, &v) == 0 && v == 0x5678u,
         "page 0 last half-word is readable");
  expect(config_flash_read_word(NULL, PAGE1_ADDR, &v) == 0 && v == 0x9ABCu,
         "page 1 first half-word is readable");
  expect(config_flash_read_word(NULL, PAGE1_ADDR + PAGE_BYTES - 2u, &v) == 0 && v == 0xDEF0u,
         "page 1 last half-word is readable");

  expect(config_flash_read_word(NULL, PAGE0_ADDR + 1u, &v) != 0,
         "odd address is rejected before reading");
  expect(config_flash_read_word(NULL, PAGE0_ADDR + PAGE_BYTES, &v) != 0,
         "address just past page 0 is rejected");
  expect(config_flash_read_word(NULL, PAGE0_ADDR - 2u, &v) != 0,
         "address before page 0 is rejected");
  expect(config_flash_read_word(NULL, PAGE1_ADDR + PAGE_BYTES, &v) != 0,
         "address just past page 1 is rejected");
  expect(config_flash_read_word(NULL, PAGE1_ADDR - 2u, &v) != 0,
         "gap between the two pages is rejected");
  expect(config_flash_read_word(NULL, PAGE0_ADDR, NULL) != 0,
         "null output pointer is rejected");

  expect(host_flash_unlock_attempts() == 0 && host_flash_lock_attempts() == 0 &&
         host_flash_erase_attempts() == 0 && host_flash_program_attempts() == 0,
         "adapter performs no Flash write or unlock");

  printf(failures ? "config flash read: %d failure(s)\n" : "config flash read: all tests passed\n", failures);
  return failures ? 1 : 0;
}
