/*
 * Board / MCU profile selection and the portable profile contract.
 *
 * Exactly one BOARD_PROFILE_* is chosen at build time. BOARD_VARIANT only
 * selects the PCB wiring, never the MCU. The portable core uses the functions
 * below; the register-level adapters live in board_startup.c.
 */
#ifndef BOARD_PROFILE_H
#define BOARD_PROFILE_H

#include <stdint.h>
#include "config.h"

/* ------------------------------------------------------------------ */
/* Selection                                                           */
/* ------------------------------------------------------------------ */
#if defined(BOARD_PROFILE_USART_ST_RC) && defined(BOARD_PROFILE_USART_GD_RE)
  #error "Two board profiles selected: choose exactly one BOARD_PROFILE_*"
#elif !defined(BOARD_PROFILE_USART_ST_RC) && !defined(BOARD_PROFILE_USART_GD_RE)
  #error "No board profile selected: define BOARD_PROFILE_USART_ST_RC or BOARD_PROFILE_USART_GD_RE"
#endif

#if (BOARD_VARIANT != 0) && (BOARD_VARIANT != 1)
  #error "Unknown BOARD_VARIANT pin combination: only wiring variants 0 and 1 exist"
#endif

#if defined(DEBUG_FORCE_MOTORS) || defined(DEBUG_BYPASS_SAFETY) || defined(DEBUG_ARM_WITHOUT_INPUT)
  #error "Debug option enables propulsion: remove it before building"
#endif

#if defined(BOARD_PROFILE_USART_GD_RE) && defined(STM32F103xE)
  #error "GD-RE profile must not be built with the STM32F1xx device headers/HAL"
#endif

/* ------------------------------------------------------------------ */
/* Shared physical layout (both MCUs keep the same usable 256 KiB)      */
/* ------------------------------------------------------------------ */
#define BOARD_FLASH_BASE        0x08000000u
#define BOARD_SRAM_BASE         0x20000000u
#define BOARD_APP_LIMIT_BYTES   (64u * 1024u)
#define BOARD_RAM_BUDGET_BYTES  (48u * 1024u)
#define BOARD_FLASH_PAGE_BYTES  2048u
#define BOARD_EEPROM_PAGE0      0x08010000u
#define BOARD_EEPROM_PAGE1      0x08020000u
#define BOARD_JOURNAL_BASE      0x0803E000u
#define BOARD_JOURNAL_END       0x0803FFFFu
#define BOARD_USABLE_FLASH_END  (BOARD_FLASH_BASE + 256u * 1024u - 1u)

/* ------------------------------------------------------------------ */
/* Per-profile constants                                               */
/* ------------------------------------------------------------------ */
#if defined(BOARD_PROFILE_USART_ST_RC)
  #define BOARD_PROFILE_NAME            "USART_ST_RC"
  #define BOARD_PROFILE_FLASH_KIB       256u
  #define BOARD_PROFILE_RAM_KIB         48u
  #define BOARD_PROFILE_VARIANT_MASK    0x3u   /* wiring variants 0 and 1 */
  #define BOARD_PROFILE_IWDG_PR         4u     /* /64 */
  #define BOARD_PROFILE_IWDG_RLR        4095u
  #define BOARD_PROFILE_IWDG_MIN_MS     4369u  /* LSI 60 kHz */
  #define BOARD_PROFILE_IWDG_MAX_MS     8738u  /* LSI 30 kHz */
  #define BOARD_PROFILE_IWDG_BOUNDS_OK  1
  #define BOARD_PROFILE_EXTERNAL_WDG   0
#elif defined(BOARD_PROFILE_USART_GD_RE)
  #define BOARD_PROFILE_NAME            "USART_GD_RE"
  #define BOARD_PROFILE_FLASH_KIB       512u
  #define BOARD_PROFILE_RAM_KIB         64u
  #define BOARD_PROFILE_VARIANT_MASK    0x1u   /* only the documented default wiring */
  #define BOARD_PROFILE_IWDG_PR         4u     /* FWDGT /64 */
  #define BOARD_PROFILE_IWDG_RLR        4095u
  /* IRC40K has no documented min/max. Do not copy the ST LSI range. */
  #define BOARD_PROFILE_IWDG_MIN_MS     0u
  #define BOARD_PROFILE_IWDG_MAX_MS     0u
  #define BOARD_PROFILE_IWDG_BOUNDS_OK  0
  #define BOARD_PROFILE_EXTERNAL_WDG   0
#endif

#if !(BOARD_PROFILE_VARIANT_MASK & (1u << BOARD_VARIANT))
  #error "BOARD_VARIANT wiring is not supported by the selected board profile"
#endif

#define BOARD_PROFILE_SYSCLK_HZ       64000000u
#define BOARD_PROFILE_PCLK1_HZ        32000000u
#define BOARD_PROFILE_PCLK2_HZ        64000000u
#define BOARD_PROFILE_ADC_DIV         4u     /* current main.c setting; B5 recalculates */
#define BOARD_PROFILE_ADC_MAX_HZ      14000000u
#define BOARD_PROFILE_PWM_FREQ_HZ      16000u
#define BOARD_PROFILE_PWM_ARR         2000u
#define BOARD_PROFILE_DEAD_TIME       48u

#if (BOARD_PROFILE_SYSCLK_HZ / 2u / BOARD_PROFILE_PWM_FREQ_HZ) != BOARD_PROFILE_PWM_ARR
  #error "PWM frequency, center-aligned ARR and SYSCLK are inconsistent"
#endif
#if (BOARD_PROFILE_SYSCLK_HZ / BOARD_PROFILE_ADC_DIV) < 1u
  #error "ADC prescaler is invalid"
#endif

/* ------------------------------------------------------------------ */
/* Descriptor and checks                                               */
/* ------------------------------------------------------------------ */
typedef enum {
  BOARD_PROFILE_ID_ST_RC = 1,
  BOARD_PROFILE_ID_GD_RE = 2
} board_profile_id_t;

typedef struct {
  board_profile_id_t id;
  const char *name;
  uint32_t flash_kib;
  uint32_t ram_kib;
  uint32_t app_limit_bytes;
  uint32_t ram_budget_bytes;
  uint32_t eeprom_page0;
  uint32_t eeprom_page1;
  uint32_t journal_base;
  uint32_t journal_end;
  uint32_t sysclk_hz;
  uint32_t pclk1_hz;
  uint32_t pclk2_hz;
  uint32_t adc_div;
  uint32_t adc_max_hz;
  uint32_t pwm_freq_hz;
  uint32_t pwm_arr;
  uint32_t dead_time;
  uint32_t iwdg_pr;
  uint32_t iwdg_rlr;
  uint32_t iwdg_timeout_min_ms;
  uint32_t iwdg_timeout_max_ms;
  uint8_t  iwdg_bounds_documented;
  uint8_t  external_watchdog_supervisor;
  uint8_t  variant_mask;
  const char *right_pwm_timer;
  const char *left_pwm_timer;
  const char *uart;
  const char *power_block;
  const char *watchdog_block;
  const char *flash_block;
} board_profile_t;

typedef struct {
  uint32_t sysclk_hz;
  uint32_t pclk2_hz;
  uint32_t adc_hz;
  uint32_t flash_kib;
  uint32_t ram_kib;
  uint32_t app_limit_bytes;
  uint32_t eeprom_page0;
  uint32_t eeprom_page1;
  uint32_t journal_base;
  uint32_t journal_end;
} board_observed_t;

typedef enum {
  BOARD_CHECK_OK = 0,
  BOARD_CHECK_PROFILE,
  BOARD_CHECK_CLOCK,
  BOARD_CHECK_WATCHDOG,
  BOARD_CHECK_MEMORY
} board_check_t;

const board_profile_t *board_profile_get(void);

/* Portable checks: no register access, usable on the host. */
board_check_t board_profile_check_memory(const board_profile_t *p, const board_observed_t *o);
board_check_t board_profile_check_clock(const board_profile_t *p, const board_observed_t *o);
board_check_t board_profile_check_adc_clock(const board_profile_t *p, const board_observed_t *o);
board_check_t board_profile_check_watchdog(const board_profile_t *p, uint32_t pr, uint32_t rlr);

const char *board_check_name(board_check_t c);

#endif /* BOARD_PROFILE_H */
