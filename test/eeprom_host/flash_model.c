/*
 * Host model of the two EEPROM Flash pages. The real eeprom.c accesses the
 * pages through absolute addresses (0x08010000 / 0x08020000), so the test
 * reserves exactly that address range in the process address space and this
 * model performs half-word programs and page erases on it.
 *
 * Semantics match the hardware as used by the firmware:
 *  - a program can only clear bits (new = old & data);
 *  - an erase sets a whole 2 KiB page to 0xFF;
 *  - an injected erase error returns before changing any byte.
 */
#include "stm32f1xx_hal.h"
#include <string.h>
#include <stdio.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#endif

#define EEPROM_HOST_BASE 0x08010000u
#define EEPROM_HOST_SIZE 0x20000u   /* two 64 KiB page banks, page size 2 KiB */

static uint8_t *flash_base;
static int erase_failures_left;
static int unlock_attempts;
static int lock_attempts;
static int erase_attempts;
static int program_attempts;
static int bounds_errors;

int host_flash_map(void) {
  if (!flash_base) {
#ifdef _WIN32
    void *p = VirtualAlloc((void *)(uintptr_t)EEPROM_HOST_BASE, EEPROM_HOST_SIZE,
                           MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
    if (!p) return 0;
    flash_base = (uint8_t *)p;
#else
    void *p = mmap((void *)(uintptr_t)EEPROM_HOST_BASE, EEPROM_HOST_SIZE,
                   PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
    if (p == MAP_FAILED) return 0;
    flash_base = (uint8_t *)p;
#endif
  }
  memset(flash_base, 0xFF, EEPROM_HOST_SIZE);
  erase_failures_left = 0;
  unlock_attempts = 0;
  lock_attempts = 0;
  erase_attempts = 0;
  program_attempts = 0;
  bounds_errors = 0;
  return 1;
}

void host_flash_set_erase_failures(int n) { erase_failures_left = n; }
int host_flash_unlock_attempts(void) { return unlock_attempts; }
int host_flash_lock_attempts(void) { return lock_attempts; }
int host_flash_erase_attempts(void) { return erase_attempts; }
int host_flash_program_attempts(void) { return program_attempts; }
int host_flash_bounds_errors(void) { return bounds_errors; }

static int page_offset(uint32_t address) {
  if (address < EEPROM_HOST_BASE || address >= EEPROM_HOST_BASE + EEPROM_HOST_SIZE) return -1;
  return (int)(address - EEPROM_HOST_BASE);
}

HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *PageError) {
  (void)PageError;
  for (uint32_t n = 0; n < pEraseInit->NbPages; n++) {
    uint32_t addr = pEraseInit->PageAddress + n * FLASH_PAGE_SIZE;
    int off = page_offset(addr);
    if (off < 0 || (off % FLASH_PAGE_SIZE) != 0) {
      bounds_errors++;
      return HAL_ERROR;
    }
    erase_attempts++;
    if (erase_failures_left > 0) {
      erase_failures_left--;
      return HAL_ERROR;      /* return before changing any byte */
    }
    memset(flash_base + off, 0xFF, FLASH_PAGE_SIZE);
  }
  return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t Address, uint64_t Data) {
  if (TypeProgram != FLASH_TYPEPROGRAM_HALFWORD) return HAL_ERROR;
  int off = page_offset(Address);
  if (off < 0 || (off % 2) != 0 || off + 1 >= (int)EEPROM_HOST_SIZE) {
    bounds_errors++;
    return HAL_ERROR;
  }
  program_attempts++;
  uint16_t old = *(uint16_t *)(flash_base + off);
  uint16_t val = old & (uint16_t)Data;      /* Flash can only clear bits */
  *(uint16_t *)(flash_base + off) = val;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_FLASH_Unlock(void) { unlock_attempts++; return HAL_OK; }
HAL_StatusTypeDef HAL_FLASH_Lock(void) { lock_attempts++; return HAL_OK; }
