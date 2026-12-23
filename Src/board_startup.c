#include "stm32f1xx_hal.h"
#include "defines.h"
#include "board_profile.h"
#include "board_safety.h"
#include "board_startup.h"
#include "power_stage.h"

/* Cross-check the portable layout constants against the real HAL headers.
 * These are compile-time facts, not something read back from the chip. */
_Static_assert(BOARD_FLASH_PAGE_BYTES == FLASH_PAGE_SIZE,
               "EEPROM page size constant differs from the HAL");
_Static_assert(BOARD_APP_LIMIT_BYTES <= (BOARD_EEPROM_PAGE0 - BOARD_FLASH_BASE),
               "application region overlaps EEPROM");
_Static_assert(BOARD_EEPROM_PAGE1 + BOARD_FLASH_PAGE_BYTES <= BOARD_JOURNAL_BASE,
               "EEPROM overlaps the journal");
_Static_assert(BOARD_JOURNAL_END <= BOARD_FLASH_BASE + 256u * 1024u - 1u,
               "journal exceeds the shared usable Flash");
_Static_assert(BOARD_RAM_BUDGET_BYTES <= 48u * 1024u, "RAM budget exceeds the contract");
_Static_assert(BOARD_SRAM_BASE == SRAM_BASE, "SRAM base differs from the CMSIS header");

/* Independent of SysTick. Roughly 50 ms at 64 MHz for one loop. */
static void busy_wait(uint32_t loops) {
  volatile uint32_t n = loops;
  while (n--) {
    __NOP();
  }
}
#define BUSY_50MS 400000u

/* Driver-input level of every bridge output. The level is the gate-off level
 * of the board wiring (explicit per pin, currently assumed active high).
 * This is NOT a claim about the timer idle state: for the low side
 * OISxN=1 (OCNIdleState SET) and CCxNP=1 (OCNPolarity LOW), so the off-state
 * pin level depends on whether polarity is applied in the off state. That is
 * modelled in power_stage.c and is not proven; hardware acceptance stays
 * closed until the schematic and measurements confirm it. */
typedef struct {
  GPIO_TypeDef *port;
  uint16_t pin;
  uint32_t safeLevel;
  power_stage_role_t role;
} bridge_pin_t;

static const bridge_pin_t bridgePins[] = {
  { LEFT_TIM_UH_PORT,  LEFT_TIM_UH_PIN,  POWER_STAGE_HS_GATE_OFF_LEVEL, POWER_STAGE_HIGH_SIDE },
  { LEFT_TIM_UL_PORT,  LEFT_TIM_UL_PIN,  POWER_STAGE_LS_GATE_OFF_LEVEL, POWER_STAGE_LOW_SIDE  },
  { LEFT_TIM_VH_PORT,  LEFT_TIM_VH_PIN,  POWER_STAGE_HS_GATE_OFF_LEVEL, POWER_STAGE_HIGH_SIDE },
  { LEFT_TIM_VL_PORT,  LEFT_TIM_VL_PIN,  POWER_STAGE_LS_GATE_OFF_LEVEL, POWER_STAGE_LOW_SIDE  },
  { LEFT_TIM_WH_PORT,  LEFT_TIM_WH_PIN,  POWER_STAGE_HS_GATE_OFF_LEVEL, POWER_STAGE_HIGH_SIDE },
  { LEFT_TIM_WL_PORT,  LEFT_TIM_WL_PIN,  POWER_STAGE_LS_GATE_OFF_LEVEL, POWER_STAGE_LOW_SIDE  },
  { RIGHT_TIM_UH_PORT, RIGHT_TIM_UH_PIN, POWER_STAGE_HS_GATE_OFF_LEVEL, POWER_STAGE_HIGH_SIDE },
  { RIGHT_TIM_UL_PORT, RIGHT_TIM_UL_PIN, POWER_STAGE_LS_GATE_OFF_LEVEL, POWER_STAGE_LOW_SIDE  },
  { RIGHT_TIM_VH_PORT, RIGHT_TIM_VH_PIN, POWER_STAGE_HS_GATE_OFF_LEVEL, POWER_STAGE_HIGH_SIDE },
  { RIGHT_TIM_VL_PORT, RIGHT_TIM_VL_PIN, POWER_STAGE_LS_GATE_OFF_LEVEL, POWER_STAGE_LOW_SIDE  },
  { RIGHT_TIM_WH_PORT, RIGHT_TIM_WH_PIN, POWER_STAGE_HS_GATE_OFF_LEVEL, POWER_STAGE_HIGH_SIDE },
  { RIGHT_TIM_WL_PORT, RIGHT_TIM_WL_PIN, POWER_STAGE_LS_GATE_OFF_LEVEL, POWER_STAGE_LOW_SIDE  },
};

#define BRIDGE_PIN_COUNT (sizeof(bridgePins) / sizeof(bridgePins[0]))

/* Test accessors: the host test verifies all 12 pins are distinct, have a
 * non-zero mask and an explicit safe level. Port index: 0=A, 1=B, 2=C. */
uint32_t board_startup_bridge_pin_count(void) { return (uint32_t)BRIDGE_PIN_COUNT; }

static uint8_t port_index(GPIO_TypeDef *port) {
  if (port == GPIOA) return 0;
  if (port == GPIOB) return 1;
  if (port == GPIOC) return 2;
  return 0xFF;
}

int board_startup_bridge_pin(uint32_t i, uint8_t *port, uint16_t *pin, uint32_t *safeLevel, int *lowSide) {
  if (i >= BRIDGE_PIN_COUNT || !port || !pin || !safeLevel || !lowSide) return 0;
  *port = port_index(bridgePins[i].port);
  *pin = bridgePins[i].pin;
  *safeLevel = bridgePins[i].safeLevel;
  *lowSide = (bridgePins[i].role == POWER_STAGE_LOW_SIDE) ? 1 : 0;
  return *port != 0xFF;
}

void board_startup_early_inhibit(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitTypeDef gpio = {0};
  gpio.Mode  = GPIO_MODE_OUTPUT_PP;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;

  for (unsigned i = 0; i < BRIDGE_PIN_COUNT; i++) {
    /* Drive the safe level first, then switch the pin to output mode. */
    HAL_GPIO_WritePin(bridgePins[i].port, bridgePins[i].pin, bridgePins[i].safeLevel);
    gpio.Pin = bridgePins[i].pin;
    HAL_GPIO_Init(bridgePins[i].port, &gpio);
  }

  /* LED for diagnostics: output low. */
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
  gpio.Pin = LED_PIN;
  HAL_GPIO_Init(LED_PORT, &gpio);

  /* The timer clocks must be on before MOE/AOE can be forced off. */
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE();
  TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  TIM8->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
}

int board_startup_clock_verify(void) {
  const board_profile_t *p = board_profile_get();

  board_observed_t o = {0};
  o.sysclk_hz = HAL_RCC_GetSysClockFreq();
  o.pclk2_hz  = HAL_RCC_GetPCLK2Freq();

#if defined(BOARD_PROFILE_USART_ST_RC)
  /* Full readback of what SystemClock_Config claims to set. */
  uint32_t cfgr = RCC->CFGR;
  if ((cfgr & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) return 0;
  /* SystemClock_Config selects RCC_PLLSOURCE_HSI_DIV2, i.e. PLLSRC = 0.
   * A set PLLSRC means HSE was selected, which this profile does not use. */
  if ((cfgr & RCC_CFGR_PLLSRC) != (RCC_PLLSOURCE_HSI_DIV2 & RCC_CFGR_PLLSRC)) return 0;
  if ((((cfgr & RCC_CFGR_PLLMULL) >> 18) + 2u) != 16u) return 0;     /* x16 */
  if ((cfgr & RCC_CFGR_HPRE)  != RCC_CFGR_HPRE_DIV1) return 0;
  if ((cfgr & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV2) return 0;
  if ((cfgr & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1) return 0;
  if ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_LATENCY_2) return 0;
  if (__HAL_RCC_GET_SYSCLK_SOURCE() != RCC_CFGR_SWS_PLL) return 0;
  if (SystemCoreClock != p->sysclk_hz) return 0;
#endif
  return board_profile_check_clock(p, &o) == BOARD_CHECK_OK;
}

int board_startup_watchdog_verify(void) {
  const board_profile_t *p = board_profile_get();
#if defined(BOARD_PROFILE_USART_ST_RC)
  if (IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) return 0;   /* update not applied */
  uint32_t pr  = IWDG->PR & 0x7u;
  uint32_t rlr = IWDG->RLR & 0xFFFu;
  return board_profile_check_watchdog(p, pr, rlr) == BOARD_CHECK_OK;
#else
  (void)p;
  return 0;   /* FWDGT verification not implemented for this profile */
#endif
}

int board_startup_systick_verify(void) {
  /* HAL_Delay below depends on SysTick; verify it instead of trusting it. */
  if ((SysTick->CTRL & SysTick_CTRL_ENABLE_Msk) == 0) return 0;
  if ((SysTick->CTRL & SysTick_CTRL_TICKINT_Msk) == 0) return 0;    /* tick IRQ enabled */
  if ((SysTick->CTRL & SysTick_CTRL_CLKSOURCE_Msk) == 0) return 0;  /* must be HCLK */
  if (SysTick->LOAD != (SystemCoreClock / 1000u - 1u)) return 0;   /* 1 ms */
  return 1;
}

int board_startup_tick_verify(void) {
  /* Prove the HAL tick actually advances. The timeout is a plain spin
   * counter, so it works even if SysTick itself is broken. */
  uint32_t t0 = HAL_GetTick();
  volatile uint32_t spins = 0;
  while (HAL_GetTick() == t0) {
    if (++spins > 1000000u) return 0;
  }
  return 1;
}

__weak uint32_t board_startup_read_flash_size_kib(void) {
  return (uint32_t)(*(volatile uint16_t *)0x1FFFF7E0u);
}

int board_startup_profile_verify(void) {
  const board_profile_t *p = board_profile_get();
#if defined(BOARD_PROFILE_USART_ST_RC)
  /* STM32F103 high-density family. RC/RD/RE share it, the Flash size below
   * distinguishes them; RAM size is not readable and is taken from the
   * density-defined profile value.
   *
   * Do not gate startup on DBGMCU_IDCODE: on STM32F10x the debug registers
   * are only readable through an attached debug port (ST errata: user-mode
   * reads return zero/undefined values). Relying on it made a power-cycle
   * look like a profile mismatch while a debugger-assisted reset passed. */
  board_observed_t o = {0};
  o.flash_kib       = board_startup_read_flash_size_kib();
  o.ram_kib         = p->ram_kib;
  o.app_limit_bytes = p->app_limit_bytes;
  o.eeprom_page0    = p->eeprom_page0;
  o.eeprom_page1    = p->eeprom_page1;
  o.journal_base    = p->journal_base;
  o.journal_end     = p->journal_end;
  return board_profile_check_memory(p, &o) == BOARD_CHECK_OK;
#else
  (void)p;
  return 0;   /* GD device identity check not implemented for this profile */
#endif
}

static volatile uint8_t powerOkLatched = 0;
static volatile uint8_t powerFaultLatched = 0;   /* sticky until reset */
static uint8_t pvdConfigured = 0;

static void power_pvd_configure(void) {
#if defined(BOARD_PROFILE_USART_ST_RC)
  if (!pvdConfigured) {
    __HAL_RCC_PWR_CLK_ENABLE();
    MODIFY_REG(PWR->CR, PWR_CR_PLS, PWR_PVDLEVEL_7);
    SET_BIT(PWR->CR, PWR_CR_PVDE);
    busy_wait(2000u);                                  /* detector settling */
    pvdConfigured = 1;
  }
#else
  (void)pvdConfigured;
#endif
}

int board_startup_power_is_stable_now(void) {
#if defined(BOARD_PROFILE_USART_ST_RC)
  power_pvd_configure();
  return ((PWR->CR & PWR_CR_PLS) == PWR_PVDLEVEL_7) &&
         ((PWR->CR & PWR_CR_PVDE) != 0) &&
         ((PWR->CSR & PWR_FLAG_PVDO) == 0);
#else
  return 0;
#endif
}

void board_startup_power_wait_stable(void) {
#if defined(BOARD_PROFILE_USART_ST_RC)
  power_pvd_configure();
  /* Wait for the PVD to release, then require it to stay released for a
   * continuous window. This keeps startup from running identity/Flash reads
   * while the supply is still ramping or bouncing. */
  for (;;) {
    while ((PWR->CSR & PWR_FLAG_PVDO) != 0) {
      __NOP();
    }
    uint32_t stable = 0u;
    for (uint32_t i = 0u; i < 200000u; i++) {
      if ((PWR->CSR & PWR_FLAG_PVDO) != 0) break;
      __NOP();
      stable++;
    }
    if (stable == 200000u) return;
  }
#else
  (void)pvdConfigured;
#endif
}

int board_startup_power_is_ok(void) { return (powerOkLatched != 0) && (powerFaultLatched == 0); }

int board_startup_power_verify(void) {
#if defined(BOARD_PROFILE_USART_ST_RC)
  int ok = board_startup_power_is_stable_now();
  if (!ok) powerFaultLatched = 1;   /* a dip is remembered even if it was brief */
  powerOkLatched = ok ? 1 : 0;
  return ok;
#else
  powerOkLatched = 0;
  return 0;   /* LVD qualification not implemented for this profile */
#endif
}

extern uint8_t enable;   /* motor enable, defined in bldc.c */

static void force_outputs_off_now(void) {
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_TIM8_CLK_ENABLE();
  TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  TIM8->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = TIM1->CCR4 = 0;
  TIM8->CCR1 = TIM8->CCR2 = TIM8->CCR3 = TIM8->CCR4 = 0;
}

void board_startup_power_recover(void) {
  __disable_irq();
  enable = 0;
  force_outputs_off_now();
  board_startup_power_wait_stable();
  NVIC_SystemReset();
  for (;;) {
    __NOP();
  }
}

void board_startup_power_hold(void) {
}

void board_startup_fail(board_diag_reason_t reason) {
  board_safety_latch(reason);
  enable = 0;

  /* Force both bridges off, whatever ran before. */
  force_outputs_off_now();

  /* Terminal safe state: no UART command processing, no arming path, no
   * dependency on SysTick or a working UART. The reason is in RAM and is also
   * blinked on the LED. */
  for (;;) {
    for (uint32_t i = 0; i < (uint32_t)reason; i++) {
      HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
      busy_wait(BUSY_50MS);
      HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_RESET);
      busy_wait(BUSY_50MS);
    }
    busy_wait(BUSY_50MS * 10u);
#if defined(BOARD_PROFILE_USART_ST_RC)
    IWDG->KR = 0xAAAAu;   /* keep the watchdog alive while staying inhibited */
#endif
  }
}
