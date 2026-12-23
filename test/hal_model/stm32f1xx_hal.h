/*
 * Host-side model of the small part of the STM32F1 HAL used by the
 * firmware sources under test. It is NOT a register map: the peripheral
 * structs only hold the fields the tested code touches, and the HAL
 * functions in hal_model.c reproduce the effects of the real library
 * (see Drivers/STM32F1xx_HAL_Driver for the modelled calls).
 *
 * Only for host tests. Never include this in a firmware build.
 */
#ifndef HOST_HAL_MODEL_H
#define HOST_HAL_MODEL_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define __IO volatile
#define __weak __attribute__((weak))
#define SRAM_BASE 0x20000000u

extern uint32_t host_primask;
static inline uint32_t __get_PRIMASK(void) { return host_primask; }
static inline void __disable_irq(void) { host_primask = 1; }
static inline void __enable_irq(void) { host_primask = 0; }

typedef struct { uint32_t CYCCNT; } DWT_Type;
extern DWT_Type host_dwt;
#define DWT (&host_dwt)

#define TIM_SR_UIF 0x00000001u
#define TIM_SR_BIF 0x00000080u

typedef enum {
  HAL_OK = 0,
  HAL_ERROR = 1,
  HAL_BUSY = 2,
  HAL_TIMEOUT = 3
} HAL_StatusTypeDef;

typedef enum {
  DISABLE = 0,
  ENABLE = 1
} FunctionalState;

/* ------------------------------------------------------------------ */
/* Peripherals                                                         */
/* ------------------------------------------------------------------ */
typedef struct {
  uint32_t CR1, CR2, SMCR, DIER, SR, EGR, CCMR1, CCMR2, CCER;
  uint32_t CNT, PSC, ARR, RCR, CCR1, CCR2, CCR3, CCR4;
  uint32_t CCR1_active, CCR2_active, CCR3_active, CCR4_active;  /* after UEV */
  uint32_t BDTR, DCR, DMAR;
} TIM_TypeDef;

/* Emulate an update event: preloaded CCRs become active and UIF is set. */
void model_timer_update_event(TIM_TypeDef *tim);

typedef struct {
  uint32_t CR1, CR2, SR, DR;
} ADC_TypeDef;

typedef struct {
  uint32_t CCR, CNDTR, CPAR, CMAR;
} DMA_Channel_TypeDef;

typedef struct {
  uint32_t CR1, CR2, CR3, BRR;
} USART_TypeDef;

typedef struct {
  uint32_t CR1, CR2, OAR1, OAR2, DR;
} I2C_TypeDef;

typedef struct {
  uint32_t CRL, CRH, IDR, ODR, BSRR, BRR, LCKR;
} GPIO_TypeDef;

typedef struct {
  uint32_t CFGR;
} RCC_TypeDef;

typedef struct {
  uint32_t ACR;
} FLASH_TypeDef;

typedef struct {
  uint32_t KR, PR, RLR, SR;
} IWDG_TypeDef;

typedef struct {
  uint32_t CR, CSR;
} PWR_TypeDef;

typedef struct {
  uint32_t IDCODE;
} DBGMCU_TypeDef;

typedef struct {
  uint32_t CTRL, LOAD, VAL, CALIB;
} SysTick_TypeDef;

extern RCC_TypeDef host_rcc;
extern FLASH_TypeDef host_flash;
extern IWDG_TypeDef host_iwdg;
extern PWR_TypeDef host_pwr;
extern DBGMCU_TypeDef host_dbgmcu;
extern SysTick_TypeDef host_systick;
extern uint32_t SystemCoreClock;

#define RCC     (&host_rcc)
#define FLASH   (&host_flash)
#define IWDG    (&host_iwdg)
#define PWR     (&host_pwr)
#define DBGMCU  (&host_dbgmcu)
#define SysTick (&host_systick)

#define RCC_CFGR_SWS       0x0000000Cu
#define RCC_CFGR_SWS_PLL   0x00000008u
#define RCC_CFGR_PLLSRC    0x00010000u
#define RCC_CFGR_PLLMULL   0x003C0000u
#define RCC_CFGR_HPRE      0x000000F0u
#define RCC_CFGR_HPRE_DIV1 0x00000000u
#define RCC_CFGR_PPRE1     0x00000700u
#define RCC_CFGR_PPRE1_DIV2 0x00000400u
#define RCC_CFGR_PPRE2     0x00003800u
#define RCC_CFGR_PPRE2_DIV1 0x00000000u

#define RCC_PLLSOURCE_HSI_DIV2 0x00000000u

#define FLASH_ACR_LATENCY   0x00000007u
#define FLASH_ACR_LATENCY_2 0x00000002u
#define FLASH_LATENCY_2     0x00000002u
void NVIC_SystemReset(void);

#define IWDG_SR_PVU 0x00000001u
#define IWDG_SR_RVU 0x00000002u

#define PWR_CR_PLS     0x000000E0u
#define PWR_CR_PVDE    0x00000010u
#define PWR_PVDLEVEL_7 0x000000E0u
#define PWR_FLAG_PVDO  0x00000002u

#define SysTick_CTRL_ENABLE_Msk    0x00000001u
#define SysTick_CTRL_TICKINT_Msk   0x00000002u
#define SysTick_CTRL_CLKSOURCE_Msk 0x00000004u

extern uint32_t host_tick;
extern int host_tick_auto_advance;
uint32_t HAL_GetTick(void);

#define SET_BIT(REG, BIT) ((REG) |= (BIT))
#define MODIFY_REG(REG, CLEARMASK, SETMASK) ((REG) = (((REG) & ~(CLEARMASK)) | (SETMASK)))
#define __NOP() do { } while (0)
#define __HAL_RCC_PWR_CLK_ENABLE() do { } while (0)
#define __HAL_RCC_GET_SYSCLK_SOURCE() (host_rcc.CFGR & RCC_CFGR_SWS)

uint32_t HAL_RCC_GetSysClockFreq(void);
uint32_t HAL_RCC_GetPCLK2Freq(void);

extern TIM_TypeDef  host_tim1, host_tim8;
extern ADC_TypeDef  host_adc1, host_adc2;
extern GPIO_TypeDef host_gpioa, host_gpiob, host_gpioc;
extern USART_TypeDef host_usart2, host_usart3;
extern I2C_TypeDef  host_i2c2;
extern DMA_Channel_TypeDef host_dma1_ch1, host_dma1_ch2, host_dma1_ch3,
                           host_dma1_ch4, host_dma1_ch5, host_dma1_ch6,
                           host_dma1_ch7;

#define TIM1        (&host_tim1)
#define TIM8        (&host_tim8)
#define ADC1        (&host_adc1)
#define ADC2        (&host_adc2)
#define GPIOA       (&host_gpioa)
#define GPIOB       (&host_gpiob)
#define GPIOC       (&host_gpioc)
#define USART2      (&host_usart2)
#define USART3      (&host_usart3)
#define I2C2        (&host_i2c2)
#define DMA1_Channel1 (&host_dma1_ch1)
#define DMA1_Channel2 (&host_dma1_ch2)
#define DMA1_Channel3 (&host_dma1_ch3)
#define DMA1_Channel4 (&host_dma1_ch4)
#define DMA1_Channel5 (&host_dma1_ch5)
#define DMA1_Channel6 (&host_dma1_ch6)
#define DMA1_Channel7 (&host_dma1_ch7)

/* ------------------------------------------------------------------ */
/* GPIO                                                                */
/* ------------------------------------------------------------------ */
#define GPIO_PIN_0  ((uint16_t)0x0001)
#define GPIO_PIN_1  ((uint16_t)0x0002)
#define GPIO_PIN_2  ((uint16_t)0x0004)
#define GPIO_PIN_3  ((uint16_t)0x0008)
#define GPIO_PIN_4  ((uint16_t)0x0010)
#define GPIO_PIN_5  ((uint16_t)0x0020)
#define GPIO_PIN_6  ((uint16_t)0x0040)
#define GPIO_PIN_7  ((uint16_t)0x0080)
#define GPIO_PIN_8  ((uint16_t)0x0100)
#define GPIO_PIN_9  ((uint16_t)0x0200)
#define GPIO_PIN_10 ((uint16_t)0x0400)
#define GPIO_PIN_11 ((uint16_t)0x0800)
#define GPIO_PIN_12 ((uint16_t)0x1000)
#define GPIO_PIN_13 ((uint16_t)0x2000)
#define GPIO_PIN_14 ((uint16_t)0x4000)
#define GPIO_PIN_15 ((uint16_t)0x8000)

#define GPIO_PIN_RESET 0u
#define GPIO_PIN_SET   1u

#define GPIO_MODE_INPUT    0x00000000u
#define GPIO_MODE_OUTPUT_PP 0x00000001u
#define GPIO_MODE_OUTPUT_OD 0x00000011u
#define GPIO_MODE_AF_PP    0x00000002u
#define GPIO_MODE_AF_OD    0x00000012u
#define GPIO_MODE_ANALOG   0x00000003u
#define GPIO_NOPULL       0x00000000u
#define GPIO_PULLUP       0x00000001u
#define GPIO_PULLDOWN     0x00000002u
#define GPIO_SPEED_FREQ_LOW  0x00000002u
#define GPIO_SPEED_FREQ_MEDIUM 0x00000001u
#define GPIO_SPEED_FREQ_HIGH 0x00000003u

typedef struct {
  uint32_t Pin;
  uint32_t Mode;
  uint32_t Pull;
  uint32_t Speed;
} GPIO_InitTypeDef;

/* ------------------------------------------------------------------ */
/* TIM                                                                 */
/* ------------------------------------------------------------------ */
#define TIM_CHANNEL_1 0x00000000u
#define TIM_CHANNEL_2 0x00000004u
#define TIM_CHANNEL_3 0x00000008u
#define TIM_CHANNEL_4 0x0000000Cu
#define TIM_CHANNEL_ALL 0x0000003Cu

#define TIM_COUNTERMODE_UP             0x00000000u
#define TIM_COUNTERMODE_CENTERALIGNED1 0x00000020u
#define TIM_CLOCKDIVISION_DIV1 0x00000000u
#define TIM_CLOCKDIVISION_DIV2 0x00000100u
#define TIM_AUTORELOAD_PRELOAD_DISABLE 0x00000000u
#define TIM_AUTORELOAD_PRELOAD_ENABLE  0x00000001u

#define TIM_TRGO_RESET  0x00000000u
#define TIM_TRGO_ENABLE 0x00000040u
#define TIM_TRGO_UPDATE 0x00000020u
#define TIM_MASTERSLAVEMODE_DISABLE 0x00000000u
#define TIM_MASTERSLAVEMODE_ENABLE  0x00000080u

#define TIM_TS_ITR0 0x00000000u
#define TIM_SLAVEMODE_GATED 0x00000050u

#define TIM_OCMODE_PWM1 0x00000060u
#define TIM_OCPOLARITY_HIGH 0x00000000u
#define TIM_OCNPOLARITY_HIGH 0x00000000u
#define TIM_OCNPOLARITY_LOW  0x00000008u
#define TIM_OCFAST_DISABLE  0x00000000u
#define TIM_OCIDLESTATE_RESET 0x00000000u
#define TIM_OCIDLESTATE_SET   0x00000004u
#define TIM_OCNIDLESTATE_RESET 0x00000000u
#define TIM_OCNIDLESTATE_SET   0x00000002u

#define TIM_OSSR_ENABLE 0x00000800u
#define TIM_OSSI_ENABLE 0x00000400u
#define TIM_LOCKLEVEL_OFF 0x00000000u
#define TIM_BREAK_DISABLE 0x00000000u
#define TIM_BREAKPOLARITY_LOW 0x00000000u
#define TIM_AUTOMATICOUTPUT_DISABLE 0x00000000u
#define TIM_AUTOMATICOUTPUT_ENABLE  0x00001000u

#define TIM_BDTR_MOE 0x00008000u
#define TIM_BDTR_AOE 0x00001000u
#define TIM_CR1_CEN  0x00000001u
#define TIM_CCER_CC1E 0x00000001u
#define TIM_CCER_CC1NE 0x00000004u
#define TIM_CCER_CC2E 0x00000010u
#define TIM_CCER_CC2NE 0x00000040u
#define TIM_CCER_CC3E 0x00000100u
#define TIM_CCER_CC3NE 0x00000400u

typedef struct {
  uint32_t Prescaler;
  uint32_t CounterMode;
  uint32_t Period;
  uint32_t ClockDivision;
  uint32_t RepetitionCounter;
  uint32_t AutoReloadPreload;
} TIM_Base_InitTypeDef;

typedef struct {
  TIM_TypeDef *Instance;
  TIM_Base_InitTypeDef Init;
  uint32_t State;
} TIM_HandleTypeDef;

typedef struct {
  uint32_t OCMode;
  uint32_t Pulse;
  uint32_t OCPolarity;
  uint32_t OCNPolarity;
  uint32_t OCFastMode;
  uint32_t OCIdleState;
  uint32_t OCNIdleState;
} TIM_OC_InitTypeDef;

typedef struct {
  uint32_t OffStateRunMode;
  uint32_t OffStateIDLEMode;
  uint32_t LockLevel;
  uint32_t DeadTime;
  uint32_t BreakState;
  uint32_t BreakPolarity;
  uint32_t AutomaticOutput;
} TIM_BreakDeadTimeConfigTypeDef;

typedef struct {
  uint32_t MasterOutputTrigger;
  uint32_t MasterSlaveMode;
} TIM_MasterConfigTypeDef;

typedef struct {
  uint32_t InputTrigger;
  uint32_t SlaveMode;
} TIM_SlaveConfigTypeDef;

/* ------------------------------------------------------------------ */
/* ADC                                                                 */
/* ------------------------------------------------------------------ */
#define ADC_SCAN_ENABLE  0x00000100u
#define ADC_SCAN_DISABLE 0x00000000u
#define ADC_DATAALIGN_RIGHT 0x00000000u
#define ADC_EXTERNALTRIGCONV_T8_TRGO 0x00000000u
#define ADC_SOFTWARE_START 0x00000000u
#define ADC_DUALMODE_REGSIMULT 0x00000000u
#define ADC_SAMPLETIME_1CYCLE_5   0x00000000u
#define ADC_SAMPLETIME_7CYCLES_5  0x00000008u
#define ADC_SAMPLETIME_239CYCLES_5 0x000000E0u
#define ADC_CHANNEL_0 0x00000000u
#define ADC_CHANNEL_1 0x00000001u
#define ADC_CHANNEL_2 0x00000002u
#define ADC_CHANNEL_3 0x00000003u
#define ADC_CHANNEL_10 0x0000000Au
#define ADC_CHANNEL_11 0x0000000Bu
#define ADC_CHANNEL_12 0x0000000Cu
#define ADC_CHANNEL_13 0x0000000Du
#define ADC_CHANNEL_14 0x0000000Eu
#define ADC_CHANNEL_15 0x0000000Fu
#define ADC_CHANNEL_TEMPSENSOR 0x00000010u
#define ADC_CR2_ADON   0x00000002u
#define ADC_CR2_DMA    0x00000100u
#define ADC_CR2_TSVREFE 0x00800000u

typedef struct {
  uint32_t ScanConvMode;
  uint32_t ContinuousConvMode;
  uint32_t DiscontinuousConvMode;
  uint32_t ExternalTrigConv;
  uint32_t DataAlign;
  uint32_t NbrOfConversion;
} ADC_InitTypeDef;

typedef struct {
  ADC_TypeDef *Instance;
  ADC_InitTypeDef Init;
} ADC_HandleTypeDef;

typedef struct {
  uint32_t SamplingTime;
  uint32_t Channel;
  uint32_t Rank;
} ADC_ChannelConfTypeDef;

typedef struct {
  uint32_t Mode;
} ADC_MultiModeTypeDef;

/* ------------------------------------------------------------------ */
/* DMA                                                                 */
/* ------------------------------------------------------------------ */
#define DMA_PERIPH_TO_MEMORY 0x00000000u
#define DMA_MEMORY_TO_PERIPH 0x00000010u
#define DMA_PINC_DISABLE 0x00000000u
#define DMA_MINC_ENABLE  0x00000080u
#define DMA_PDATAALIGN_BYTE 0x00000000u
#define DMA_MDATAALIGN_BYTE 0x00000000u
#define DMA_CIRCULAR 0x00000100u
#define DMA_NORMAL   0x00000000u
#define DMA_PRIORITY_LOW 0x00000000u
#define DMA_PRIORITY_MEDIUM 0x00000100u
#define DMA_CCR_EN   0x00000001u
#define DMA_CCR_TCIE 0x00000002u
#define DMA_CCR_MSIZE_1 0x00000400u
#define DMA_CCR_PSIZE_1 0x00000100u
#define DMA_CCR_MINC 0x00000080u
#define DMA_CCR_CIRC 0x00000020u

typedef struct {
  uint32_t Direction;
  uint32_t PeriphInc;
  uint32_t MemInc;
  uint32_t PeriphDataAlignment;
  uint32_t MemDataAlignment;
  uint32_t Mode;
  uint32_t Priority;
} DMA_InitTypeDef;

typedef struct {
  DMA_Channel_TypeDef *Instance;
  DMA_InitTypeDef Init;
} DMA_HandleTypeDef;

/* ------------------------------------------------------------------ */
/* UART / I2C                                                          */
/* ------------------------------------------------------------------ */
#define UART_WORDLENGTH_8B 0x00000000u
#define UART_STOPBITS_1 0x00000000u
#define UART_PARITY_NONE 0x00000000u
#define UART_MODE_TX_RX 0x0000000Cu
#define UART_HWCONTROL_NONE 0x00000000u
#define UART_OVERSAMPLING_16 0x00000000u
#define UART_IT_IDLE 0x00000010u

typedef struct {
  uint32_t BaudRate;
  uint32_t WordLength;
  uint32_t StopBits;
  uint32_t Parity;
  uint32_t Mode;
  uint32_t HwFlowCtl;
  uint32_t OverSampling;
} UART_InitTypeDef;

typedef struct {
  USART_TypeDef *Instance;
  UART_InitTypeDef Init;
  DMA_HandleTypeDef *hdmarx;
  DMA_HandleTypeDef *hdmatx;
  uint32_t gState;
} UART_HandleTypeDef;

#define I2C_DUTYCYCLE_2 0x00000000u
#define I2C_ADDRESSINGMODE_7BIT 0x00004000u
#define I2C_DUALADDRESS_DISABLE 0x00000000u
#define I2C_GENERALCALL_DISABLE 0x00000000u
#define I2C_NOSTRETCH_DISABLE 0x00000000u

typedef struct {
  uint32_t ClockSpeed;
  uint32_t DutyCycle;
  uint32_t OwnAddress1;
  uint32_t AddressingMode;
  uint32_t DualAddressMode;
  uint32_t OwnAddress2;
  uint32_t GeneralCallMode;
  uint32_t NoStretchMode;
} I2C_InitTypeDef;

typedef struct {
  I2C_TypeDef *Instance;
  I2C_InitTypeDef Init;
  DMA_HandleTypeDef *hdmarx;
  DMA_HandleTypeDef *hdmatx;
} I2C_HandleTypeDef;

/* ------------------------------------------------------------------ */
/* Flash                                                               */
/* ------------------------------------------------------------------ */
#define FLASH_PAGE_SIZE 2048u
#define FLASH_TYPEERASE_PAGES 0x00000000u
#define FLASH_TYPEPROGRAM_HALFWORD 0x00000001u

typedef struct {
  uint32_t TypeErase;
  uint32_t PageAddress;
  uint32_t NbPages;
} FLASH_EraseInitTypeDef;

/* ------------------------------------------------------------------ */
/* Interrupt numbers used by the tested sources                         */
/* ------------------------------------------------------------------ */
typedef enum {
  DMA1_Channel1_IRQn = 11,
  DMA1_Channel2_IRQn = 12,
  DMA1_Channel3_IRQn = 13,
  DMA1_Channel4_IRQn = 14,
  DMA1_Channel5_IRQn = 15,
  DMA1_Channel6_IRQn = 16,
  DMA1_Channel7_IRQn = 17,
  USART2_IRQn = 38,
  USART3_IRQn = 39,
  I2C2_EV_IRQn = 33,
  I2C2_ER_IRQn = 34
} IRQn_Type;

/* ------------------------------------------------------------------ */
/* RCC / misc macros                                                   */
/* ------------------------------------------------------------------ */
#define __HAL_RCC_AFIO_CLK_ENABLE()          do { } while (0)
#define __HAL_RCC_GPIOA_CLK_ENABLE()         do { } while (0)
#define __HAL_RCC_GPIOB_CLK_ENABLE()         do { } while (0)
#define __HAL_RCC_GPIOC_CLK_ENABLE()         do { } while (0)
#define __HAL_RCC_TIM1_CLK_ENABLE()          do { } while (0)
#define __HAL_RCC_TIM8_CLK_ENABLE()          do { } while (0)
#define __HAL_RCC_ADC1_CLK_ENABLE()          do { } while (0)
#define __HAL_RCC_ADC2_CLK_ENABLE()          do { } while (0)
#define __HAL_RCC_DMA1_CLK_ENABLE()          do { } while (0)
#define __HAL_RCC_DMA1_CLK_DISABLE()         do { } while (0)
#define __HAL_RCC_USART2_CLK_ENABLE()        do { } while (0)
#define __HAL_RCC_USART2_CLK_DISABLE()       do { } while (0)
#define __HAL_RCC_USART3_CLK_ENABLE()        do { } while (0)
#define __HAL_RCC_USART3_CLK_DISABLE()       do { } while (0)
#define __HAL_RCC_I2C2_CLK_ENABLE()          do { } while (0)
#define __HAL_RCC_I2C2_FORCE_RESET()         do { } while (0)
#define __HAL_RCC_I2C2_RELEASE_RESET()       do { } while (0)
#define __HAL_AFIO_REMAP_ADC1_ETRGREG_ENABLE() do { } while (0)
#define __HAL_ADC_ENABLE(__HANDLE__)         ((__HANDLE__)->Instance->CR2 |= ADC_CR2_ADON)
#define __HAL_TIM_ENABLE(__HANDLE__)         ((__HANDLE__)->Instance->CR1 |= TIM_CR1_CEN)
#define __HAL_TIM_DISABLE(__HANDLE__)        ((__HANDLE__)->Instance->CR1 &= ~TIM_CR1_CEN)
#define __HAL_TIM_MOE_ENABLE(__HANDLE__)     model_tim_moe_enable(__HANDLE__)
#define __HAL_TIM_MOE_DISABLE(__HANDLE__)    ((__HANDLE__)->Instance->BDTR &= ~TIM_BDTR_MOE)
#define __HAL_UART_ENABLE_IT(__HANDLE__, __IT__) do { (void)(__HANDLE__); (void)(__IT__); } while (0)
#define __HAL_LINKDMA(__HANDLE__, __PPP_DMA_FIELD__, __DMA_HANDLE__) \
  do { (__HANDLE__)->__PPP_DMA_FIELD__ = &(__DMA_HANDLE__); } while (0)

/* ------------------------------------------------------------------ */
/* HAL functions implemented by hal_model.c                            */
/* ------------------------------------------------------------------ */
HAL_StatusTypeDef HAL_GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *GPIO_Init);
void HAL_GPIO_DeInit(GPIO_TypeDef *GPIOx, uint32_t GPIO_Pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, uint32_t PinState);
void HAL_GPIO_TogglePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin);
void HAL_NVIC_SetPriority(IRQn_Type IRQn, uint32_t PreemptPriority, uint32_t SubPriority);
void HAL_NVIC_EnableIRQ(IRQn_Type IRQn);
void HAL_NVIC_DisableIRQ(IRQn_Type IRQn);
HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *hdma);
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *hdma);
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_I2C_Init(I2C_HandleTypeDef *hi2c);
HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADCEx_MultiModeConfigChannel(ADC_HandleTypeDef *hadc, ADC_MultiModeTypeDef *multimode);
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *hadc, ADC_ChannelConfTypeDef *sConfig);
HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *htim);
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *htim, TIM_OC_InitTypeDef *sConfig, uint32_t Channel);
HAL_StatusTypeDef HAL_TIMEx_ConfigBreakDeadTime(TIM_HandleTypeDef *htim, TIM_BreakDeadTimeConfigTypeDef *sBreakDeadTimeConfig);
HAL_StatusTypeDef HAL_TIMEx_MasterConfigSynchronization(TIM_HandleTypeDef *htim, TIM_MasterConfigTypeDef *sMasterConfig);
HAL_StatusTypeDef HAL_TIM_SlaveConfigSynchronization(TIM_HandleTypeDef *htim, TIM_SlaveConfigTypeDef *sSlaveConfig);
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t Channel);
HAL_StatusTypeDef HAL_TIMEx_PWMN_Start(TIM_HandleTypeDef *htim, uint32_t Channel);

/* Flash operations: implemented by the host flash model linked into the
 * EEPROM test only (test/eeprom_host/flash_model.c). */
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *PageError);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t Address, uint64_t Data);
HAL_StatusTypeDef HAL_FLASH_Unlock(void);
HAL_StatusTypeDef HAL_FLASH_Lock(void);

/* GPIO init trace (hal_model.c) */
int model_gpio_init_count(void);
int model_gpio_init_entry(int i, int *port, uint32_t *pin, uint32_t *odr, int *written);
int model_gpio_init_moe(int i);

/* MOE model hooks (hal_model.c) */
void model_reset(void);
void model_tim_moe_enable(TIM_HandleTypeDef *htim);
void model_authorize_outputs(int authorized);
int  model_moe_fronts(void);
int  model_forbidden_moe_fronts(void);
int  model_last_front_authorized(void);

#ifdef __cplusplus
}
#endif
#endif /* HOST_HAL_MODEL_H */
