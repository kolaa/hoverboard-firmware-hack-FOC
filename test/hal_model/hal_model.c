/*
 * Host-side HAL model. The PWM start functions reproduce the effects of the
 * real STM32F1 HAL (Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c and
 * stm32f1xx_hal_tim_ex.c): enabling a PWM channel also enables the main output
 * (MOE) on break-capable timers such as TIM1/TIM8.
 */
#include "stm32f1xx_hal.h"
#include <string.h>

TIM_TypeDef  host_tim1, host_tim8;
ADC_TypeDef  host_adc1, host_adc2;
GPIO_TypeDef host_gpioa, host_gpiob, host_gpioc;
USART_TypeDef host_usart2, host_usart3;
I2C_TypeDef  host_i2c2;
DMA_Channel_TypeDef host_dma1_ch1, host_dma1_ch2, host_dma1_ch3,
                    host_dma1_ch4, host_dma1_ch5, host_dma1_ch6,
                    host_dma1_ch7;
RCC_TypeDef host_rcc;
FLASH_TypeDef host_flash;
IWDG_TypeDef host_iwdg;
PWR_TypeDef host_pwr;
DBGMCU_TypeDef host_dbgmcu;
SysTick_TypeDef host_systick;
uint32_t SystemCoreClock = 64000000u;
uint32_t host_tick;
int host_tick_auto_advance;
uint32_t host_primask;
DWT_Type host_dwt;

#define MAX_GPIO_INITS 32
typedef struct {
  int port;          /* 0=A, 1=B, 2=C */
  uint32_t pin;
  uint32_t odr;      /* ODR at the moment HAL_GPIO_Init was called */
  int written;       /* HAL_GPIO_WritePin was called for this pin before Init */
  int moe;           /* any timer had MOE set at that moment */
} GpioInitEvent;

static GpioInitEvent gpioInits[MAX_GPIO_INITS];
static int gpioInitCount;
static uint32_t gpioWritten[3];   /* one bitmask per port */

static int gpio_port_index(GPIO_TypeDef *p) {
  if (p == GPIOA) return 0;
  if (p == GPIOB) return 1;
  if (p == GPIOC) return 2;
  return 0;
}

int model_gpio_init_count(void) { return gpioInitCount; }

int model_gpio_init_moe(int i) {
  if (i < 0 || i >= gpioInitCount) return -1;
  return gpioInits[i].moe;
}

int model_gpio_init_entry(int i, int *port, uint32_t *pin, uint32_t *odr, int *written) {
  if (i < 0 || i >= gpioInitCount) return 0;
  if (port) *port = gpioInits[i].port;
  if (pin) *pin = gpioInits[i].pin;
  if (odr) *odr = gpioInits[i].odr;
  if (written) *written = gpioInits[i].written;
  return 1;
}

#define MAX_FRONTS 64
typedef struct {
  int timer;        /* 1 or 8 */
  int authorized;   /* value of the authorization flag when MOE rose */
} MoeFront;

static MoeFront fronts[MAX_FRONTS];
static int frontCount;
static int authorizedOutputs;

static void record_front(TIM_HandleTypeDef *htim) {
  if (frontCount < MAX_FRONTS) {
    fronts[frontCount].timer = (htim->Instance == TIM8) ? 8 : 1;
    fronts[frontCount].authorized = authorizedOutputs;
    frontCount++;
  }
}

void model_reset(void) {
  memset(&host_tim1, 0, sizeof(host_tim1));
  memset(&host_tim8, 0, sizeof(host_tim8));
  memset(&host_adc1, 0, sizeof(host_adc1));
  memset(&host_adc2, 0, sizeof(host_adc2));
  memset(&host_gpioa, 0, sizeof(host_gpioa));
  memset(&host_gpiob, 0, sizeof(host_gpiob));
  memset(&host_gpioc, 0, sizeof(host_gpioc));
  memset(&host_usart2, 0, sizeof(host_usart2));
  memset(&host_usart3, 0, sizeof(host_usart3));
  memset(&host_i2c2, 0, sizeof(host_i2c2));
  memset(&host_dma1_ch1, 0, sizeof(host_dma1_ch1));
  memset(&host_dma1_ch2, 0, sizeof(host_dma1_ch2));
  memset(&host_dma1_ch3, 0, sizeof(host_dma1_ch3));
  memset(&host_dma1_ch4, 0, sizeof(host_dma1_ch4));
  memset(&host_dma1_ch5, 0, sizeof(host_dma1_ch5));
  memset(&host_dma1_ch6, 0, sizeof(host_dma1_ch6));
  memset(&host_dma1_ch7, 0, sizeof(host_dma1_ch7));
  memset(&host_rcc, 0, sizeof(host_rcc));
  memset(&host_flash, 0, sizeof(host_flash));
  memset(&host_iwdg, 0, sizeof(host_iwdg));
  memset(&host_pwr, 0, sizeof(host_pwr));
  memset(&host_dbgmcu, 0, sizeof(host_dbgmcu));
  memset(&host_systick, 0, sizeof(host_systick));
  SystemCoreClock = 64000000u;
  host_tick = 0;
  host_tick_auto_advance = 0;
  host_primask = 0;
  memset(&host_dwt, 0, sizeof(host_dwt));
  memset(fronts, 0, sizeof(fronts));
  frontCount = 0;
  authorizedOutputs = 0;
  memset(gpioInits, 0, sizeof(gpioInits));
  gpioInitCount = 0;
  memset(gpioWritten, 0, sizeof(gpioWritten));
}

void model_authorize_outputs(int authorized) {
  authorizedOutputs = authorized;
}

int model_moe_fronts(void) { return frontCount; }

int model_forbidden_moe_fronts(void) {
  int n = 0;
  for (int i = 0; i < frontCount; i++) {
    if (!fronts[i].authorized) n++;
  }
  return n;
}

int model_last_front_authorized(void) {
  return frontCount > 0 ? fronts[frontCount - 1].authorized : 0;
}

void model_timer_update_event(TIM_TypeDef *tim) {
  tim->CCR1_active = tim->CCR1;
  tim->CCR2_active = tim->CCR2;
  tim->CCR3_active = tim->CCR3;
  tim->CCR4_active = tim->CCR4;
  tim->SR |= TIM_SR_UIF;
}

void model_tim_moe_enable(TIM_HandleTypeDef *htim) {
  if ((htim->Instance->BDTR & TIM_BDTR_MOE) == 0) {
    htim->Instance->BDTR |= TIM_BDTR_MOE;
    record_front(htim);
  }
}

/* TIM_CCxChannelCmd from stm32f1xx_hal_tim.c */
static void tim_ccx_channel_cmd(TIM_TypeDef *TIMx, uint32_t channel, uint32_t channelState) {
  uint32_t tmp = 0;
  tmp = channelState << (channel >> 2);
  if (channel == TIM_CHANNEL_1) {
    TIMx->CCER &= ~TIM_CCER_CC1E;
  } else if (channel == TIM_CHANNEL_2) {
    TIMx->CCER &= ~(TIM_CCER_CC1E << 4);
  } else {
    TIMx->CCER &= ~(TIM_CCER_CC1E << 8);
  }
  TIMx->CCER |= tmp;
}

/* TIM_CCxNChannelCmd from stm32f1xx_hal_tim_ex.c */
static void tim_ccxn_channel_cmd(TIM_TypeDef *TIMx, uint32_t channel, uint32_t channelState) {
  uint32_t tmp = 0;
  tmp = channelState << (channel >> 2);
  if (channel == TIM_CHANNEL_1) {
    TIMx->CCER &= ~TIM_CCER_CC1NE;
  } else if (channel == TIM_CHANNEL_2) {
    TIMx->CCER &= ~(TIM_CCER_CC1NE << 4);
  } else {
    TIMx->CCER &= ~(TIM_CCER_CC1NE << 8);
  }
  TIMx->CCER |= tmp << 2;
}

HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel) {
  tim_ccx_channel_cmd(htim->Instance, Channel, 1);
  /* TIM1 and TIM8 are break instances: the real HAL enables MOE here. */
  __HAL_TIM_MOE_ENABLE(htim);
  __HAL_TIM_ENABLE(htim);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef *htim, uint32_t Channel) {
  tim_ccxn_channel_cmd(htim->Instance, Channel, 1);
  __HAL_TIM_MOE_ENABLE(htim);
  __HAL_TIM_ENABLE(htim);
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *htim) {
  htim->Instance->ARR = htim->Init.Period;
  htim->Instance->PSC = htim->Init.Prescaler;
  htim->Instance->RCR = htim->Init.RepetitionCounter;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *htim, TIM_OC_InitTypeDef *sConfig, uint32_t Channel) {
  volatile uint32_t *ccr = (Channel == TIM_CHANNEL_1) ? &htim->Instance->CCR1
                         : (Channel == TIM_CHANNEL_2) ? &htim->Instance->CCR2
                                                     : &htim->Instance->CCR3;
  *ccr = sConfig->Pulse;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIMEx_ConfigBreakDeadTime(TIM_HandleTypeDef *htim, TIM_BreakDeadTimeConfigTypeDef *cfg) {
  /* Real HAL updates only the break/dead-time fields; MOE is not changed. */
  uint32_t bdtr = htim->Instance->BDTR;
  bdtr &= ~(0xFFu | 0x400u | 0x800u | 0x1000u);
  bdtr |= (cfg->DeadTime & 0xFFu);
  bdtr |= cfg->OffStateIDLEMode | cfg->OffStateRunMode | cfg->AutomaticOutput;
  htim->Instance->BDTR = bdtr;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIMEx_MasterConfigSynchronization(TIM_HandleTypeDef *htim, TIM_MasterConfigTypeDef *cfg) {
  htim->Instance->CR2 |= cfg->MasterOutputTrigger | cfg->MasterSlaveMode;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_TIM_SlaveConfigSynchronization(TIM_HandleTypeDef *htim, TIM_SlaveConfigTypeDef *cfg) {
  htim->Instance->SMCR |= cfg->InputTrigger | cfg->SlaveMode;
  return HAL_OK;
}

HAL_StatusTypeDef HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init) {
  if (gpioInitCount < MAX_GPIO_INITS) {
    int pi = gpio_port_index(GPIOx);
    gpioInits[gpioInitCount].port = pi;
    gpioInits[gpioInitCount].pin = GPIO_Init->Pin;
    gpioInits[gpioInitCount].odr = (GPIOx->ODR & GPIO_Init->Pin) ? 1u : 0u;
    gpioInits[gpioInitCount].written = (gpioWritten[pi] & GPIO_Init->Pin) ? 1 : 0;
    gpioInits[gpioInitCount].moe = ((TIM1->BDTR | TIM8->BDTR) & TIM_BDTR_MOE) ? 1 : 0;
    gpioInitCount++;
  }
  return HAL_OK;
}

void HAL_GPIO_DeInit(GPIO_TypeDef *GPIOx, uint32_t GPIO_Pin) { (void)GPIOx; (void)GPIO_Pin; }

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, uint32_t PinState) {
  if (PinState) GPIOx->ODR |= GPIO_Pin;
  else          GPIOx->ODR &= ~GPIO_Pin;
  gpioWritten[gpio_port_index(GPIOx)] |= GPIO_Pin;
}

void HAL_GPIO_TogglePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin) {
  GPIOx->ODR ^= GPIO_Pin;
}

/* The clock model derives the bus frequencies from the configured registers
 * and the model SystemCoreClock, like the real HAL does from RCC. */
uint32_t HAL_GetTick(void) {
  if (host_tick_auto_advance) host_tick++;
  return host_tick;
}

uint32_t HAL_RCC_GetSysClockFreq(void) { return SystemCoreClock; }

uint32_t HAL_RCC_GetPCLK2Freq(void) {
  uint32_t ppre2 = host_rcc.CFGR & RCC_CFGR_PPRE2;
  if (ppre2 == RCC_CFGR_PPRE2_DIV1) return SystemCoreClock;
  return SystemCoreClock / 2u;
}
void HAL_NVIC_SetPriority(IRQn_Type IRQn, uint32_t PreemptPriority, uint32_t SubPriority) { (void)IRQn; (void)PreemptPriority; (void)SubPriority; }
void HAL_NVIC_EnableIRQ(IRQn_Type IRQn) { (void)IRQn; }
void HAL_NVIC_DisableIRQ(IRQn_Type IRQn) { (void)IRQn; }
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *hdma) { (void)hdma; return HAL_OK; }
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *hdma) { (void)hdma; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart) { (void)huart; return HAL_OK; }
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *hi2c) { (void)hi2c; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *hadc) { (void)hadc; return HAL_OK; }
HAL_StatusTypeDef HAL_ADCEx_MultiModeConfigChannel(ADC_HandleTypeDef *hadc, ADC_MultiModeTypeDef *multimode) { (void)hadc; (void)multimode; return HAL_OK; }
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *hadc, ADC_ChannelConfTypeDef *sConfig) { (void)hadc; (void)sConfig; return HAL_OK; }

/* The flash functions are provided by the EEPROM host model when needed. If
 * they are not linked, these weak fallbacks keep the MOE test independent. */
__weak HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *PageError) {
  (void)pEraseInit; (void)PageError; return HAL_ERROR;
}
__weak HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t Address, uint64_t Data) {
  (void)TypeProgram; (void)Address; (void)Data; return HAL_ERROR;
}
__weak HAL_StatusTypeDef HAL_FLASH_Unlock(void) { return HAL_OK; }
__weak HAL_StatusTypeDef HAL_FLASH_Lock(void) { return HAL_OK; }
