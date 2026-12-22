/*
 * B1: clock/SysTick/watchdog readback in the startup adapter.
 *
 * Regression for the inverted PLL-source check: SystemClock_Config uses
 * RCC_PLLSOURCE_HSI_DIV2, for which RCC_CFGR_PLLSRC is 0. The adapter must
 * accept that and reject a PLL driven from HSE.
 */
#include <stdio.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"
#include "board_profile.h"
#include "board_startup.h"

#ifdef _WIN32
#include <windows.h>
#else
#include <sys/mman.h>
#endif

/* The chip Flash-size register lives at 0x1FFFF7E0. Map its page in the host
 * process so board_startup_profile_verify() can be exercised unchanged. */
#define FLASH_SIZE_ADDR 0x1FFFF7E0u
#define FLASH_SIZE_PAGE 0x1FFFF000u
#define FLASH_SIZE_LEN  0x1000u

static int map_flash_size(uint16_t kib) {
#ifdef _WIN32
  void *p = VirtualAlloc((void *)(uintptr_t)FLASH_SIZE_PAGE, FLASH_SIZE_LEN,
                         MEM_RESERVE | MEM_COMMIT, PAGE_READWRITE);
  if (!p) return 0;
#else
  void *p = mmap((void *)(uintptr_t)FLASH_SIZE_PAGE, FLASH_SIZE_LEN,
                 PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0);
  if (p == MAP_FAILED) return 0;
#endif
  *(volatile uint16_t *)(uintptr_t)FLASH_SIZE_ADDR = kib;
  return 1;
}

uint8_t enable;   /* referenced by the diagnostic path of board_startup.c */

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static void set_valid(void) {
  model_reset();
  SystemCoreClock = 64000000u;
  host_rcc.CFGR = RCC_CFGR_SWS_PLL | RCC_CFGR_HPRE_DIV1 | RCC_CFGR_PPRE1_DIV2 |
                  RCC_CFGR_PPRE2_DIV1 | (14u << 18);   /* PLLMUL x16, PLLSRC=0 */
  host_flash.ACR = FLASH_ACR_LATENCY_2;
  host_iwdg.PR = 4;          /* /64 */
  host_iwdg.RLR = 4095;
  host_iwdg.SR = 0;
  host_systick.CTRL = SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_TICKINT_Msk | SysTick_CTRL_CLKSOURCE_Msk;
  host_systick.LOAD = SystemCoreClock / 1000u - 1u;
}

int main(void) {
  set_valid();
  expect(board_startup_clock_verify() == 1, "HSI/2 PLL x16 clock accepted");

  set_valid();
  host_rcc.CFGR |= RCC_CFGR_PLLSRC;   /* HSE selected */
  expect(board_startup_clock_verify() == 0, "HSE PLL source rejected");

  set_valid();
  host_rcc.CFGR &= ~RCC_CFGR_SWS;
  expect(board_startup_clock_verify() == 0, "non-PLL system clock rejected");

  set_valid();
  host_rcc.CFGR = (host_rcc.CFGR & ~RCC_CFGR_PLLMULL) | (15u << 18);   /* x17 */
  expect(board_startup_clock_verify() == 0, "wrong PLL multiplier rejected");

  set_valid();
  host_rcc.CFGR &= ~RCC_CFGR_PPRE1;   /* APB1 = HCLK, not /2 */
  expect(board_startup_clock_verify() == 0, "wrong APB1 divider rejected");

  set_valid();
  host_flash.ACR = 1;
  expect(board_startup_clock_verify() == 0, "wrong Flash latency rejected");

  set_valid();
  SystemCoreClock = 63000000u;
  expect(board_startup_clock_verify() == 0, "wrong SystemCoreClock rejected");

  set_valid();
  expect(board_startup_systick_verify() == 1, "valid 1 ms SysTick accepted");
  host_systick.LOAD++;
  expect(board_startup_systick_verify() == 0, "wrong SysTick reload rejected");
  set_valid();
  host_systick.CTRL &= ~SysTick_CTRL_CLKSOURCE_Msk;
  expect(board_startup_systick_verify() == 0, "SysTick not on HCLK rejected");
  set_valid();
  host_systick.CTRL = SysTick_CTRL_ENABLE_Msk | SysTick_CTRL_CLKSOURCE_Msk;   /* 5: no TICKINT */
  expect(board_startup_systick_verify() == 0, "SysTick without tick interrupt rejected");
  set_valid();
  host_systick.CTRL &= ~SysTick_CTRL_ENABLE_Msk;
  expect(board_startup_systick_verify() == 0, "stopped SysTick rejected");

  set_valid();
  host_tick = 0;
  host_tick_auto_advance = 1;
  expect(board_startup_tick_verify() == 1, "advancing HAL tick accepted");
  host_tick_auto_advance = 0;
  expect(board_startup_tick_verify() == 0, "stalled HAL tick rejected by the bounded wait");

  set_valid();
  expect(board_startup_watchdog_verify() == 1, "IWDG /64 reload 4095 accepted");
  host_iwdg.PR = 3;
  expect(board_startup_watchdog_verify() == 0, "wrong IWDG prescaler rejected");
  set_valid();
  host_iwdg.RLR = 4094;
  expect(board_startup_watchdog_verify() == 0, "wrong IWDG reload rejected");
  set_valid();
  host_iwdg.SR = IWDG_SR_PVU;
  expect(board_startup_watchdog_verify() == 0, "pending IWDG update rejected");

  /* Profile identity: DEV_ID/Flash size against the ST-RC profile. */
  set_valid();
  host_dbgmcu.IDCODE = 0x414u;    /* STM32F103 high-density */
  expect(map_flash_size(256) == 1, "Flash-size register page mapped in host RAM");
  expect(board_startup_profile_verify() == 1, "matching device and 256 KiB Flash accepted");
  *(volatile uint16_t *)(uintptr_t)FLASH_SIZE_ADDR = 512;
  expect(board_startup_profile_verify() == 0, "512 KiB Flash rejected by the 256 KiB profile");
  *(volatile uint16_t *)(uintptr_t)FLASH_SIZE_ADDR = 256;
  host_dbgmcu.IDCODE = 0x410u;    /* medium-density */
  expect(board_startup_profile_verify() == 0, "wrong device ID rejected");

  /* Power: PVD enabled, PVDO low means the supply is above the threshold. */
  set_valid();
  host_pwr.CR = 0;
  host_pwr.CSR = 0;
  expect(board_startup_power_verify() == 1, "supply above PVD threshold accepted");
  expect((host_pwr.CR & PWR_CR_PVDE) != 0, "PVD is enabled and read back");
  expect((host_pwr.CR & PWR_CR_PLS) == PWR_PVDLEVEL_7, "PVD level is read back");
  host_pwr.CR &= ~PWR_CR_PLS;
  expect(board_startup_power_verify() == 0, "wrong PVD level readback rejected");
  host_pwr.CR |= PWR_PVDLEVEL_7;
  host_pwr.CSR = PWR_FLAG_PVDO;
  expect(board_startup_power_verify() == 0, "supply below PVD threshold rejected");

  /* A dip injected at each of the three startup transitions (initial,
   * after the 500 ms delay, after the power latch) stops the sequence. */
  for (int dip = 0; dip < 3; dip++) {
    int reached = -1;
    host_pwr.CR = PWR_PVDLEVEL_7 | PWR_CR_PVDE;
    host_pwr.CSR = 0;
    for (int step = 0; step < 3; step++) {
      if (step == dip) host_pwr.CSR |= PWR_FLAG_PVDO;
      if (!board_startup_power_verify()) { reached = step; break; }
    }
    char msg[64];
    snprintf(msg, sizeof(msg), "power dip at startup transition %d is latched", dip);
    expect(reached == dip, msg);
  }

  printf(failures ? "startup clock: %d failure(s)\n" : "startup clock: all tests passed\n", failures);
  return failures ? 1 : 0;
}
