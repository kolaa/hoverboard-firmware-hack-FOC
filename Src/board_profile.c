#include "board_profile.h"

/* ------------------------------------------------------------------ */
/* Compile-time memory map contract. It must hold for both profiles.   */
/* ------------------------------------------------------------------ */
_Static_assert(BOARD_APP_LIMIT_BYTES <= (BOARD_EEPROM_PAGE0 - BOARD_FLASH_BASE),
               "application image overlaps the first EEPROM page");
_Static_assert((BOARD_EEPROM_PAGE0 + BOARD_FLASH_PAGE_BYTES) <= BOARD_EEPROM_PAGE1,
               "EEPROM pages overlap");
_Static_assert((BOARD_EEPROM_PAGE1 + BOARD_FLASH_PAGE_BYTES) <= BOARD_JOURNAL_BASE,
               "EEPROM overlaps the boot journal");
_Static_assert(BOARD_JOURNAL_BASE < BOARD_JOURNAL_END,
               "boot journal range is empty");
_Static_assert(BOARD_JOURNAL_END <= BOARD_USABLE_FLASH_END,
               "boot journal exceeds the usable 256 KiB of Flash");
_Static_assert(BOARD_RAM_BUDGET_BYTES <= 48u * 1024u,
               "RAM budget exceeds the agreed 48 KiB");
_Static_assert((BOARD_JOURNAL_END + 1u - BOARD_JOURNAL_BASE) % BOARD_FLASH_PAGE_BYTES == 0,
               "boot journal is not a whole number of 2 KiB pages");

#if defined(BOARD_PROFILE_USART_ST_RC)
static const board_profile_t profile = {
  .id = BOARD_PROFILE_ID_ST_RC,
  .name = BOARD_PROFILE_NAME,
  .flash_kib = BOARD_PROFILE_FLASH_KIB,
  .ram_kib = BOARD_PROFILE_RAM_KIB,
  .app_limit_bytes = BOARD_APP_LIMIT_BYTES,
  .ram_budget_bytes = BOARD_RAM_BUDGET_BYTES,
  .eeprom_page0 = BOARD_EEPROM_PAGE0,
  .eeprom_page1 = BOARD_EEPROM_PAGE1,
  .journal_base = BOARD_JOURNAL_BASE,
  .journal_end = BOARD_JOURNAL_END,
  .sysclk_hz = BOARD_PROFILE_SYSCLK_HZ,
  .pclk1_hz = BOARD_PROFILE_PCLK1_HZ,
  .pclk2_hz = BOARD_PROFILE_PCLK2_HZ,
  .adc_div = BOARD_PROFILE_ADC_DIV,
  .adc_max_hz = BOARD_PROFILE_ADC_MAX_HZ,
  .pwm_freq_hz = BOARD_PROFILE_PWM_FREQ_HZ,
  .pwm_arr = BOARD_PROFILE_PWM_ARR,
  .dead_time = BOARD_PROFILE_DEAD_TIME,
  .iwdg_pr = BOARD_PROFILE_IWDG_PR,
  .iwdg_rlr = BOARD_PROFILE_IWDG_RLR,
  .iwdg_timeout_min_ms = BOARD_PROFILE_IWDG_MIN_MS,
  .iwdg_timeout_max_ms = BOARD_PROFILE_IWDG_MAX_MS,
  .iwdg_bounds_documented = BOARD_PROFILE_IWDG_BOUNDS_OK,
  .external_watchdog_supervisor = BOARD_PROFILE_EXTERNAL_WDG,
  .variant_mask = BOARD_PROFILE_VARIANT_MASK,
  .right_pwm_timer = "TIM1",
  .left_pwm_timer = "TIM8",
  .uart = "USART2 PA2/PA3",
  .power_block = "PVD",
  .watchdog_block = "IWDG",
  .flash_block = "FPEC high-density",
};
#else
static const board_profile_t profile = {
  .id = BOARD_PROFILE_ID_GD_RE,
  .name = BOARD_PROFILE_NAME,
  .flash_kib = BOARD_PROFILE_FLASH_KIB,
  .ram_kib = BOARD_PROFILE_RAM_KIB,
  .app_limit_bytes = BOARD_APP_LIMIT_BYTES,
  .ram_budget_bytes = BOARD_RAM_BUDGET_BYTES,
  .eeprom_page0 = BOARD_EEPROM_PAGE0,
  .eeprom_page1 = BOARD_EEPROM_PAGE1,
  .journal_base = BOARD_JOURNAL_BASE,
  .journal_end = BOARD_JOURNAL_END,
  .sysclk_hz = BOARD_PROFILE_SYSCLK_HZ,
  .pclk1_hz = BOARD_PROFILE_PCLK1_HZ,
  .pclk2_hz = BOARD_PROFILE_PCLK2_HZ,
  .adc_div = BOARD_PROFILE_ADC_DIV,
  .adc_max_hz = BOARD_PROFILE_ADC_MAX_HZ,
  .pwm_freq_hz = BOARD_PROFILE_PWM_FREQ_HZ,
  .pwm_arr = BOARD_PROFILE_PWM_ARR,
  .dead_time = BOARD_PROFILE_DEAD_TIME,
  .iwdg_pr = BOARD_PROFILE_IWDG_PR,
  .iwdg_rlr = BOARD_PROFILE_IWDG_RLR,
  .iwdg_timeout_min_ms = BOARD_PROFILE_IWDG_MIN_MS,
  .iwdg_timeout_max_ms = BOARD_PROFILE_IWDG_MAX_MS,
  .iwdg_bounds_documented = BOARD_PROFILE_IWDG_BOUNDS_OK,
  .external_watchdog_supervisor = BOARD_PROFILE_EXTERNAL_WDG,
  .variant_mask = BOARD_PROFILE_VARIANT_MASK,
  .right_pwm_timer = "TIMER0",
  .left_pwm_timer = "TIMER7",
  .uart = "USART1 PA2/PA3",
  .power_block = "LVD",
  .watchdog_block = "FWDGT",
  .flash_block = "FMC HD bank0",
};
#endif

const board_profile_t *board_profile_get(void) { return &profile; }

const char *board_check_name(board_check_t c) {
  switch (c) {
    case BOARD_CHECK_OK:       return "OK";
    case BOARD_CHECK_PROFILE:  return "PROFILE";
    case BOARD_CHECK_CLOCK:    return "CLOCK";
    case BOARD_CHECK_WATCHDOG: return "WATCHDOG";
    case BOARD_CHECK_MEMORY:   return "MEMORY";
    default:                   return "UNKNOWN";
  }
}

board_check_t board_profile_check_memory(const board_profile_t *p, const board_observed_t *o) {
  if (!p || !o) return BOARD_CHECK_PROFILE;

  if (o->flash_kib != p->flash_kib || o->ram_kib != p->ram_kib) return BOARD_CHECK_PROFILE;
  if (o->app_limit_bytes != p->app_limit_bytes) return BOARD_CHECK_MEMORY;

  /* All differences are checked in this order (no a + b that can wrap). */
  if (o->eeprom_page0 < BOARD_FLASH_BASE) return BOARD_CHECK_MEMORY;
  if (o->eeprom_page0 - BOARD_FLASH_BASE < o->app_limit_bytes) return BOARD_CHECK_MEMORY;
  if (o->eeprom_page1 < o->eeprom_page0) return BOARD_CHECK_MEMORY;
  if (o->eeprom_page1 - o->eeprom_page0 < BOARD_FLASH_PAGE_BYTES) return BOARD_CHECK_MEMORY;
  if (o->journal_base < o->eeprom_page1) return BOARD_CHECK_MEMORY;
  if (o->journal_base - o->eeprom_page1 < BOARD_FLASH_PAGE_BYTES) return BOARD_CHECK_MEMORY;
  if (o->journal_end <= o->journal_base) return BOARD_CHECK_MEMORY;

  uint64_t usableEnd = (uint64_t)BOARD_FLASH_BASE + (uint64_t)o->flash_kib * 1024u;
  if ((uint64_t)o->journal_end >= usableEnd) return BOARD_CHECK_MEMORY;
  if (((o->journal_end - o->journal_base + 1u) % BOARD_FLASH_PAGE_BYTES) != 0) return BOARD_CHECK_MEMORY;
  if ((uint64_t)p->ram_budget_bytes > (uint64_t)o->ram_kib * 1024u) return BOARD_CHECK_MEMORY;
  return BOARD_CHECK_OK;
}

board_check_t board_profile_check_clock(const board_profile_t *p, const board_observed_t *o) {
  if (!p || !o) return BOARD_CHECK_PROFILE;
  if (o->sysclk_hz == 0 || o->pclk2_hz == 0) return BOARD_CHECK_CLOCK;
  if (o->sysclk_hz != p->sysclk_hz) return BOARD_CHECK_CLOCK;
  if (o->pclk2_hz != p->pclk2_hz) return BOARD_CHECK_CLOCK;
  return BOARD_CHECK_OK;
}

board_check_t board_profile_check_adc_clock(const board_profile_t *p, const board_observed_t *o) {
  if (!p || !o) return BOARD_CHECK_PROFILE;
  if (o->pclk2_hz == 0 || p->adc_div == 0) return BOARD_CHECK_CLOCK;
  if (o->adc_hz != o->pclk2_hz / p->adc_div) return BOARD_CHECK_CLOCK;
  if (o->adc_hz > p->adc_max_hz) return BOARD_CHECK_CLOCK;
  return BOARD_CHECK_OK;
}

board_check_t board_profile_check_watchdog(const board_profile_t *p, uint32_t pr, uint32_t rlr) {
  if (!p) return BOARD_CHECK_PROFILE;
  if (pr != p->iwdg_pr || rlr != p->iwdg_rlr) return BOARD_CHECK_WATCHDOG;
  if (!p->iwdg_bounds_documented && !p->external_watchdog_supervisor) {
    return BOARD_CHECK_WATCHDOG;   /* do not claim an unproven timeout */
  }
  return BOARD_CHECK_OK;
}
