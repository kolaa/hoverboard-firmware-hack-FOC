/*
 * B1: portable board-profile contract. Compiled once per profile; it checks
 * the selected descriptor and every rejection path without any register
 * access.
 */
#include <stdio.h>
#include "board_profile.h"

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static board_observed_t nominal(void) {
  const board_profile_t *p = board_profile_get();
  board_observed_t o = {0};
  o.sysclk_hz = p->sysclk_hz;
  o.pclk2_hz = p->pclk2_hz;
  o.adc_hz = o.pclk2_hz / p->adc_div;
  o.flash_kib = p->flash_kib;
  o.ram_kib = p->ram_kib;
  o.app_limit_bytes = p->app_limit_bytes;
  o.eeprom_page0 = p->eeprom_page0;
  o.eeprom_page1 = p->eeprom_page1;
  o.journal_base = p->journal_base;
  o.journal_end = p->journal_end;
  return o;
}

int main(void) {
  const board_profile_t *p = board_profile_get();
  printf("profile: %s, flash %u KiB, RAM %u KiB, timer R/L %s/%s, UART %s\n",
         p->name, p->flash_kib, p->ram_kib, p->right_pwm_timer, p->left_pwm_timer, p->uart);

#if defined(BOARD_PROFILE_USART_ST_RC)
  expect(p->id == BOARD_PROFILE_ID_ST_RC, "selected descriptor is ST-RC");
  expect(p->flash_kib == 256 && p->ram_kib == 48, "ST-RC memory sizes");
  expect(p->iwdg_bounds_documented == 1, "ST-RC watchdog bounds are documented");
  expect(p->iwdg_timeout_min_ms == 4369 && p->iwdg_timeout_max_ms == 8738, "ST-RC LSI bounds");
#else
  expect(p->id == BOARD_PROFILE_ID_GD_RE, "selected descriptor is GD-RE");
  expect(p->flash_kib == 512 && p->ram_kib == 64, "GD-RE memory sizes");
  expect(p->iwdg_bounds_documented == 0, "GD-RE does not claim undocumented IRC40K bounds");
  expect(p->iwdg_timeout_min_ms == 0 && p->iwdg_timeout_max_ms == 0, "ST LSI bounds were not copied");
#endif

  board_observed_t o = nominal();
  expect(board_profile_check_memory(p, &o) == BOARD_CHECK_OK, "nominal memory map accepted");
  expect(board_profile_check_clock(p, &o) == BOARD_CHECK_OK, "nominal clock accepted");

  board_observed_t bad = o;
  bad.flash_kib++;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_PROFILE, "wrong Flash size rejected");

  bad = o;
  bad.journal_base = o.eeprom_page1;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_MEMORY, "journal overlapping EEPROM rejected");

  bad = o;
  bad.journal_end = BOARD_FLASH_BASE + o.flash_kib * 1024u;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_MEMORY, "journal beyond usable Flash rejected");

  bad = o;
  bad.app_limit_bytes = (o.eeprom_page0 - BOARD_FLASH_BASE) + 1;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_MEMORY, "application overlapping EEPROM rejected");

  bad = o;
  bad.journal_end = bad.journal_base;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_MEMORY, "empty journal range rejected");

  /* Extreme values must not wrap into an accepted range. */
  bad = o;
  bad.flash_kib = 0xFFFFFFFFu;
  bad.journal_end = 0xFFFFFFFFu;
  expect(board_profile_check_memory(p, &bad) != BOARD_CHECK_OK, "extreme Flash/journal values rejected");
  bad = o;
  bad.eeprom_page0 = 0;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_MEMORY, "EEPROM below Flash base rejected");
  bad = o;
  bad.journal_base = 0xFFFFFFFFu;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_MEMORY, "journal base after its end rejected");
  bad = o;
  bad.journal_end = bad.journal_base + 1u;   // not page aligned
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_MEMORY, "unaligned journal end rejected");
  bad = o;
  bad.ram_kib = 0xFFFFFFFFu;
  expect(board_profile_check_memory(p, &bad) == BOARD_CHECK_PROFILE, "impossible RAM size rejected");

  board_observed_t clk = o;
  clk.sysclk_hz = 0;
  expect(board_profile_check_clock(p, &clk) == BOARD_CHECK_CLOCK, "zero clock rejected");
  clk = o;
  clk.sysclk_hz--;
  expect(board_profile_check_clock(p, &clk) == BOARD_CHECK_CLOCK, "wrong clock rejected");
  clk = o;
  clk.pclk2_hz /= 2;
  expect(board_profile_check_clock(p, &clk) == BOARD_CHECK_CLOCK, "wrong APB2 clock rejected");

  /* ADC clock: the real /4 configuration is above 14 MHz (known B5 defect),
   * so only the shape of the check is asserted here. */
  board_observed_t adc = o;
  adc.pclk2_hz = 48000000u;
  adc.adc_hz = 12000000u;
  expect(board_profile_check_adc_clock(p, &adc) == BOARD_CHECK_OK, "12 MHz ADC clock accepted");
  adc.adc_hz = 16000000u;
  expect(board_profile_check_adc_clock(p, &adc) == BOARD_CHECK_CLOCK, "16 MHz ADC clock rejected");
  adc = o;
  adc.adc_hz = 10666666u;   /* /6 value while the profile still says /4 */
  expect(board_profile_check_adc_clock(p, &adc) == BOARD_CHECK_CLOCK, "ADC clock inconsistent with divider rejected");

#if defined(BOARD_PROFILE_USART_ST_RC)
  expect(board_profile_check_watchdog(p, p->iwdg_pr, p->iwdg_rlr) == BOARD_CHECK_OK, "ST-RC watchdog readback accepted");
  expect(board_profile_check_watchdog(p, p->iwdg_pr, p->iwdg_rlr - 1) == BOARD_CHECK_WATCHDOG, "wrong watchdog reload rejected");
#else
  expect(board_profile_check_watchdog(p, p->iwdg_pr, p->iwdg_rlr) == BOARD_CHECK_WATCHDOG, "GD-RE watchdog without proven bounds rejected");
#endif
  expect(board_profile_check_watchdog(p, p->iwdg_pr + 1, p->iwdg_rlr) == BOARD_CHECK_WATCHDOG, "wrong watchdog prescaler rejected");

  printf(failures ? "board_profile: %d failure(s)\n" : "board_profile: all tests passed\n", failures);
  return failures ? 1 : 0;
}
