/*
 * Host test for STM32F103 profile qualification. On STM32F10x the
 * DBGMCU_IDCODE register is only readable through an attached debug port;
 * firmware running without a debugger reads zero/errata values. That must
 * not look like a hardware profile mismatch. The flash-size identity remains
 * enforced.
 */
#include <stdio.h>
#include "stm32f1xx_hal.h"
#include "board_profile.h"
#include "board_startup.h"

DBGMCU_TypeDef host_dbgmcu;
PWR_TypeDef host_pwr;
RCC_TypeDef host_rcc;
FLASH_TypeDef host_flash;
GPIO_TypeDef host_gpioa, host_gpiob, host_gpioc;
TIM_TypeDef host_tim1, host_tim8;
IWDG_TypeDef host_iwdg;
SysTick_TypeDef host_systick;
uint32_t SystemCoreClock;
uint32_t host_primask;
uint8_t enable;
static uint32_t test_flash_kib;

uint32_t board_startup_read_flash_size_kib(void) {
  return test_flash_kib;
}

HAL_StatusTypeDef HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init) {
  (void)GPIOx; (void)GPIO_Init; return HAL_OK;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, uint32_t PinState) {
  (void)GPIOx; (void)GPIO_Pin; (void)PinState;
}
uint32_t HAL_RCC_GetSysClockFreq(void) { return 0u; }
uint32_t HAL_RCC_GetPCLK2Freq(void) { return 0u; }
uint32_t HAL_GetTick(void) { return 0u; }
void NVIC_SystemReset(void) { }
void board_safety_latch(board_diag_reason_t reason) { (void)reason; }

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

int main(void) {
  test_flash_kib = 256u;

  /* ST-Link/OpenOCD session value a debugger would see. */
  host_dbgmcu.IDCODE = 0x10036414u;
  expect(board_startup_profile_verify() == 1,
         "matching flash with debugger-visible IDCODE accepted");

  /* STM32F103 errata: debug registers are not readable in user mode. */
  host_dbgmcu.IDCODE = 0u;
  expect(board_startup_profile_verify() == 1,
         "unavailable IDCODE without debugger is not a mismatch");

  /* Observed standalone value on the bench board. */
  host_dbgmcu.IDCODE = 0x00000307u;
  expect(board_startup_profile_verify() == 1,
         "non-debug IDCODE value is not a mismatch");

  test_flash_kib = 128u;
  expect(board_startup_profile_verify() == 0,
         "wrong flash size is still rejected");
  test_flash_kib = 512u;
  expect(board_startup_profile_verify() == 0,
         "too-large flash size is still rejected");

  printf(failures ? "board_startup_profile: %d failure(s)\n"
                  : "board_startup_profile: all tests passed\n", failures);
  return failures ? 1 : 0;
}
