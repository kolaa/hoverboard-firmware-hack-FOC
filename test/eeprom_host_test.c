/*
 * B0 / E01 reproduction from docs/ARM-12.3-T0-offline-audit.md section 4.
 *
 * One page is VALID, the other ERASED. 511 slots are filled with values for
 * virtual addresses 1000/1001, then a write that needs a page transfer is
 * issued. The transfer is made to fail at its final erase, and one more erase
 * fails during the following EE_Init. Both pages then end up marked VALID and
 * the next EE_Init formats them, silently losing both saved variables.
 *
 * The test asserts the safe outcome (data preserved or an explicit error),
 * so it FAILS on the current eeprom.c. That is the intended B0 result.
 */
#include <stdio.h>
#include "stm32f1xx_hal.h"
#include "eeprom.h"

uint16_t VirtAddVarTab[NB_OF_VAR] = {
  1000, 1001, 1002, 1003, 1004, 1005, 1006, 1007, 1008, 1009,
  1010, 1011, 1012, 1013, 1014, 1015, 1016, 1017, 1018
};

int host_flash_map(void);
void host_flash_set_erase_failures(int n);
int host_flash_erase_attempts(void);
int host_flash_program_attempts(void);
int host_flash_bounds_errors(void);

#define PAGE0_ADDR 0x08010000u
#define PAGE1_ADDR 0x08020000u

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static uint16_t header(uint32_t addr) { return *(volatile uint16_t *)addr; }

/* Run one direction. reverse swaps which physical page is initially VALID. */
static void run_case(int eraseFailures, int reverse) {
  const uint32_t valid   = reverse ? PAGE1_ADDR : PAGE0_ADDR;
  const uint32_t erased  = reverse ? PAGE0_ADDR : PAGE1_ADDR;
  const char *dir = reverse ? "page1 valid" : "page0 valid";

  printf("-- case: %d erase failure(s), %s --\n", eraseFailures, dir);
  expect(host_flash_map(), "address range 0x08010000..0x0802FFFF mapped in RAM");
  *(volatile uint16_t *)valid = VALID_PAGE;
  *(volatile uint16_t *)erased = ERASED;

  int writeErrors = 0;
  for (int i = 0; i < 511; i++) {
    uint16_t status = EE_WriteVariable((i % 2) ? 1001 : 1000, 123);
    if (status != HAL_OK) writeErrors++;
  }
  expect(writeErrors == 0, "511 slots written without error");

  host_flash_set_erase_failures(eraseFailures);
  uint16_t transferStatus = EE_WriteVariable(1001, 456);
  if (eraseFailures > 0) {
    expect(transferStatus != HAL_OK, "page transfer reports the injected erase failure");
  } else {
    expect(transferStatus == HAL_OK, "page transfer succeeds");
  }

  if (eraseFailures >= 2) {
    /* The audit observed both pages marked VALID after this EE_Init. */
    uint16_t initStatus = EE_Init();
    printf("     after first EE_Init: status=%u page0=0x%04X page1=0x%04X\n",
           initStatus, header(PAGE0_ADDR), header(PAGE1_ADDR));
    expect(header(PAGE0_ADDR) == VALID_PAGE && header(PAGE1_ADDR) == VALID_PAGE,
           "reproduction: both pages are marked VALID");
  }

  host_flash_set_erase_failures(0);
  uint16_t finalStatus = EE_Init();
  printf("     after last EE_Init:  status=%u page0=0x%04X page1=0x%04X\n",
         finalStatus, header(PAGE0_ADDR), header(PAGE1_ADDR));

  uint16_t v1000 = 0, v1001 = 0;
  uint16_t r1000 = EE_ReadVariable(1000, &v1000);
  uint16_t r1001 = EE_ReadVariable(1001, &v1001);
  printf("     read 1000: status=%u value=%u, read 1001: status=%u value=%u\n",
         r1000, v1000, r1001, v1001);

  if (eraseFailures == 0) {
    expect(r1000 == 0 && v1000 == 123, "healthy control: 1000 keeps 123");
    expect(r1001 == 0 && v1001 == 456, "healthy control: 1001 keeps 456");
  } else if (eraseFailures == 1) {
    expect(r1000 == 0 && v1000 == 123, "single failure: 1000 keeps 123");
    expect(r1001 == 0 && v1001 == 456, "single failure: 1001 keeps 456");
  } else {
    /* Desired outcome: either the data is still readable or the start
     * refuses to continue instead of formatting the pages. */
    int preserved = (r1000 == 0 && r1001 == 0);
    expect(preserved || finalStatus != HAL_OK,
           "double failure: no silent loss of both saved variables");
  }

  expect(host_flash_bounds_errors() == 0, "no Flash access outside the two EEPROM pages");
}

int main(void) {
  run_case(0, 0);
  run_case(1, 0);
  run_case(2, 0);
  run_case(0, 1);
  run_case(1, 1);
  run_case(2, 1);

  printf(failures ? "EEPROM host model: %d failure(s)\n" : "EEPROM host model: all tests passed\n", failures);
  return failures ? 1 : 0;
}
