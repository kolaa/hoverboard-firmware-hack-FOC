
#include <stdbool.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"

#define NUNCHUK_I2C_ADDRESS 0xA4

extern void noteControlFrame(int16_t cmd1, int16_t cmd2);   // valid command + neutral confirmation

TIM_HandleTypeDef TimHandle;
TIM_HandleTypeDef TimHandle2;
uint8_t  ppm_count = 0;
uint8_t  pwm_count = 0;
volatile uint32_t timeoutCntGen = TIMEOUT;
volatile uint8_t  timeoutFlgGen = 0;
uint8_t  nunchuk_data[6] = {0};

uint8_t i2cBuffer[2];
nunchuk_state nunchukState = NUNCHUK_CONNECTING;

extern I2C_HandleTypeDef hi2c2;
extern DMA_HandleTypeDef hdma_i2c2_rx;
extern DMA_HandleTypeDef hdma_i2c2_tx;

#if defined(CONTROL_PPM_LEFT) || defined(CONTROL_PPM_RIGHT)
volatile uint16_t ppm_captured_value[PPM_NUM_CHANNELS + 1] = {500, 500};
static   uint16_t ppm_captured_value_buffer[PPM_NUM_CHANNELS+1] = {500, 500};
static volatile uint32_t ppm_seq = 0;      // seqlock: odd while the ISR publishes a new frame
volatile uint32_t ppm_timeout = 0;
volatile uint8_t  ppm_lost = 0;            // set by SysTick, consumed by the main loop

bool ppm_valid = true;

void PPM_ISR_Callback(void) {
  // Dummy loop with 16 bit count wrap around
  uint16_t rc_delay = TIM2->CNT;
  TIM2->CNT = 0;

  if (rc_delay > 3000) {
    if (ppm_valid && ppm_count == PPM_NUM_CHANNELS) {
      ppm_timeout = 0;
      timeoutCntGen = 0;
      timeoutFlgGen = 0;
      /* Publish the new frame atomically (seqlock): the main loop never reads
       * a half-updated frame and SysTick never writes this array. */
      ppm_seq++;                           // odd: update in progress
      for (uint8_t i = 0; i <= PPM_NUM_CHANNELS; i++) {
        ppm_captured_value[i] = ppm_captured_value_buffer[i];
      }
      ppm_seq++;                           // even: frame published
      noteControlFrame((int16_t)(ppm_captured_value_buffer[0] - 500) * 2,
                       (int16_t)(ppm_captured_value_buffer[1] - 500) * 2);
    }
    ppm_valid = true;
    ppm_count = 0;
  }
  else if (ppm_count < PPM_NUM_CHANNELS && IN_RANGE(rc_delay, 900, 2100)){
    ppm_captured_value_buffer[ppm_count++] = CLAMP(rc_delay, 1000, 2000) - 1000;
  } else {
    ppm_valid = false;
  }
}

// SysTick executes once each ms
void PPM_SysTick_Callback(void) {
  ppm_timeout++;
  // Stop after 500 ms without PPM signal
  if(ppm_timeout > 500) {
    ppm_timeout = 0;
    ppm_lost    = 1;                       // do not touch the captured values from here (race with EXTI)
  }
}

// Get a consistent snapshot of the captured PPM values (called from the main loop)
void PPM_GetSnapshot(uint16_t *snapshot) {
  uint32_t seq1, seq2;
  do {
    seq1 = ppm_seq;
    for (uint8_t i = 0; i <= PPM_NUM_CHANNELS; i++) snapshot[i] = ppm_captured_value[i];
    seq2 = ppm_seq;
  } while ((seq1 & 1) || (seq1 != seq2));

  if (ppm_lost) {                          // No valid signal for more than 500 ms -> neutral values
    ppm_lost = 0;
    for (uint8_t i = 0; i <= PPM_NUM_CHANNELS; i++) snapshot[i] = 500;
  }
}

void PPM_Init(void) {
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /*Configure GPIO pin : PA3 */
  GPIO_InitStruct.Pin = PPM_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(PPM_PORT, &GPIO_InitStruct);

  __HAL_RCC_TIM2_CLK_ENABLE();
  TimHandle.Instance = TIM2;
  TimHandle.Init.Period = UINT16_MAX;
  TimHandle.Init.Prescaler = (SystemCoreClock/DELAY_TIM_FREQUENCY_US)-1;;
  TimHandle.Init.ClockDivision = 0;
  TimHandle.Init.CounterMode = TIM_COUNTERMODE_UP;
  HAL_TIM_Base_Init(&TimHandle);

  #if defined(CONTROL_PPM_LEFT)  
  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);
  #endif

  #if defined(CONTROL_PPM_RIGHT)  
  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  #endif

  HAL_TIM_Base_Start(&TimHandle);
}
#endif


#if defined(CONTROL_PWM_LEFT) || defined(CONTROL_PWM_RIGHT)
 /*
  * Illustration of the PWM functionality
  * CH1 ________|‾‾‾‾‾‾‾‾‾‾|________
  * CH2 ______________|‾‾‾‾‾‾‾‾‾‾‾|________
  *             ↑     ↑    ↑      ↑
  * TIM2       RST  SAVE RC_CH1 RC_CH1
 */

volatile uint16_t pwm_captured_ch1_value = 500;
volatile uint16_t pwm_captured_ch2_value = 500;
static uint16_t pwm_CNT_prev_ch1 = 0;
static uint16_t pwm_CNT_prev_ch2 = 0;
volatile uint32_t pwm_timeout_ch1 = 0;
volatile uint32_t pwm_timeout_ch2 = 0;

void PWM_ISR_CH1_Callback(void) {
  // Dummy loop with 16 bit count wrap around
  if(HAL_GPIO_ReadPin(PWM_PORT_CH1, PWM_PIN_CH1)) {   // Rising  Edge interrupt -> save timer value OR reset timer
    if (HAL_GPIO_ReadPin(PWM_PORT_CH2, PWM_PIN_CH2)) {
      pwm_CNT_prev_ch1 = TIM2->CNT;
    } else {
      TIM2->CNT = 0;
      pwm_CNT_prev_ch1 = 0;
    }
  } else {                                    // Falling Edge interrupt -> measure pulse duration
    uint16_t rc_signal = TIM2->CNT - pwm_CNT_prev_ch1;
    if (IN_RANGE(rc_signal, 900, 2100)){
      timeoutCntGen = 0;
      timeoutFlgGen = 0;
      pwm_timeout_ch1 = 0;
      pwm_captured_ch1_value = CLAMP(rc_signal, 1000, 2000) - 1000;
      noteControlFrame((int16_t)(pwm_captured_ch1_value - 500) * 2, (int16_t)(pwm_captured_ch2_value - 500) * 2);
    }
  }
}

void PWM_ISR_CH2_Callback(void) {
  // Dummy loop with 16 bit count wrap around
  if(HAL_GPIO_ReadPin(PWM_PORT_CH2, PWM_PIN_CH2)) {   // Rising  Edge interrupt -> save timer value OR reset timer
    if (HAL_GPIO_ReadPin(PWM_PORT_CH1, PWM_PIN_CH1)) {
      pwm_CNT_prev_ch2 = TIM2->CNT;
    } else {
      TIM2->CNT = 0;
      pwm_CNT_prev_ch2 = 0;
    }
  } else {                                    // Falling Edge interrupt -> measure pulse duration
    uint16_t rc_signal = TIM2->CNT - pwm_CNT_prev_ch2;
    if (IN_RANGE(rc_signal, 900, 2100)){
      timeoutCntGen = 0;
      timeoutFlgGen = 0;
      pwm_timeout_ch2 = 0;
      pwm_captured_ch2_value = CLAMP(rc_signal, 1000, 2000) - 1000;
      noteControlFrame((int16_t)(pwm_captured_ch1_value - 500) * 2, (int16_t)(pwm_captured_ch2_value - 500) * 2);
    }
  }
}

// SysTick executes once each ms
void PWM_SysTick_Callback(void) {
  pwm_timeout_ch1++;
  pwm_timeout_ch2++;
  // Stop after 500 ms without PWM signal
  if(pwm_timeout_ch1 > 500) {
    pwm_captured_ch1_value = 500;
    pwm_timeout_ch1 = 0;
  }
  if(pwm_timeout_ch2 > 500) {
    pwm_captured_ch2_value = 500;
    pwm_timeout_ch2 = 0;
  }
}

void PWM_Init(void) {
  // PWM Timer (TIM2)
  __HAL_RCC_TIM2_CLK_ENABLE();
  TimHandle.Instance            = TIM2;
  TimHandle.Init.Period         = UINT16_MAX;
  TimHandle.Init.Prescaler      = (SystemCoreClock/DELAY_TIM_FREQUENCY_US)-1;;
  TimHandle.Init.ClockDivision  = 0;
  TimHandle.Init.CounterMode    = TIM_COUNTERMODE_UP;
  HAL_TIM_Base_Init(&TimHandle);  
  
  // Channel 1 (steering)
  GPIO_InitTypeDef GPIO_InitStruct1 = {0};
  // Configure GPIO pin : PA2 (Left) or PB10 (Right)
  GPIO_InitStruct1.Pin          = PWM_PIN_CH1;
  GPIO_InitStruct1.Mode         = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct1.Speed        = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct1.Pull         = GPIO_PULLDOWN;
  HAL_GPIO_Init(PWM_PORT_CH1, &GPIO_InitStruct1);

  // Channel 2 (speed)
  GPIO_InitTypeDef GPIO_InitStruct2 = {0};
  /*Configure GPIO pin : PA3 (Left) or PB11 (Right) */
  GPIO_InitStruct2.Pin          = PWM_PIN_CH2;
  GPIO_InitStruct2.Mode         = GPIO_MODE_IT_RISING_FALLING;
  GPIO_InitStruct2.Speed        = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct2.Pull         = GPIO_PULLDOWN;
  HAL_GPIO_Init(PWM_PORT_CH2, &GPIO_InitStruct2);

  #ifdef CONTROL_PWM_LEFT
  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI2_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI2_IRQn);
  HAL_NVIC_SetPriority(EXTI3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI3_IRQn);
  #endif

  #ifdef CONTROL_PWM_RIGHT
  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
  #endif

  // Start timer
  HAL_TIM_Base_Start(&TimHandle);
}
#endif

uint8_t Nunchuk_tx(uint8_t i2cBuffer[], uint8_t i2cBufferLength) {
  if(HAL_I2C_Master_Transmit(&hi2c2,NUNCHUK_I2C_ADDRESS,(uint8_t*)i2cBuffer, i2cBufferLength, 5) == HAL_OK) {
    return true;
  }
  return false;
}

uint8_t Nunchuk_rx(uint8_t i2cBuffer[], uint8_t i2cBufferLength) {
  if(HAL_I2C_Master_Receive(&hi2c2,NUNCHUK_I2C_ADDRESS,(uint8_t*)i2cBuffer, i2cBufferLength, 5) == HAL_OK) {
    return true;
  }
  return false;
}

uint8_t Nunchuk_Init(void) {
  //-- START -- init WiiNunchuk
  i2cBuffer[0] = 0xF0;
  i2cBuffer[1] = 0x55;

  if(Nunchuk_tx(i2cBuffer, 2) == false) {
    return false;
  }
  HAL_Delay(10);

  i2cBuffer[0] = 0xFB;
  i2cBuffer[1] = 0x00;

  if(Nunchuk_tx(i2cBuffer, 2) == false) {
    return false;
  }
  HAL_Delay(10);

  return true;
}

uint8_t Nunchuk_Connect() {
  /* Initialise / re-initialise I2C peripheral */
  I2C_Init();
  
  /* Initialise / re-initialise nunchuk */
  if(Nunchuk_Init() == true) {
    nunchukState = NUNCHUK_CONNECTED;
    return true;
  } else {
    return false;
  }
}

nunchuk_state Nunchuk_Read(void) {
  static uint8_t  delay_counter = 0;
  static uint8_t  readStep = 0;
  static uint32_t readTick = 0;
  static uint8_t  nunchuk_rx[6];
  uint16_t checksum = 0;
  uint8_t success = true;
  uint8_t i = 0;

  switch(nunchukState) {
    case NUNCHUK_DISCONNECTED:
      success = false;
      /* Delay a bit before reconnecting */
      if(delay_counter++ > 100) {
        success = Nunchuk_Connect();
        delay_counter = 0;
      }
      break;
      
    case NUNCHUK_CONNECTING:
    case NUNCHUK_RECONNECTING:
        /* Try to reconnect once, if fails again fall back to disconnected state */
        success = Nunchuk_Connect();
        if(!success) {
          nunchukState = NUNCHUK_DISCONNECTED;
        }
      break;

    case NUNCHUK_CONNECTED:
      /* Non-blocking read sequence: request, wait ~3 ms, read 6 bytes, wait ~3 ms, validate */
      switch (readStep) {
        case 0:
          /* Send read address of 0x00 to the Nunchuk */
          i2cBuffer[0] = 0x00;
          timeoutCntGen = 0;               // the read spans several main loop passes
          if(!Nunchuk_tx(i2cBuffer, 1)) {
            success = false;
          }
          readStep = 1;
          readTick = HAL_GetTick();
          break;
        case 1:
          if (HAL_GetTick() - readTick >= 3) {
            /* Clear the receive buffer and read back 6 bytes from the Nunchuk */
            for(i = 0; i<6; i++) {
              nunchuk_rx[i] = 0;
            }
            if(!Nunchuk_rx(nunchuk_rx, 6)) {
              success = false;
            }
            readStep = 2;
            readTick = HAL_GetTick();
          }
          break;
        default:
          if (HAL_GetTick() - readTick >= 3) {
            readStep = 0;
            /* Checksum the receive buffer to ensure it is not in an error condition, i.e. all 0x00 or 0xFF */
            for(i = 0; i<6; i++) {
              checksum += nunchuk_rx[i];
            }
            if(checksum == 0 || checksum == 0x5FA) {
              success = false;
            } else {
              /* Publish only fully validated data to the control */
              for(i = 0; i<6; i++) {
                nunchuk_data[i] = nunchuk_rx[i];
              }
              noteControlFrame((int16_t)(nunchuk_rx[0] - 127) * 8, (int16_t)(nunchuk_rx[1] - 128) * 8);
            }
          }
          break;
      }

      /* Comms failure or timeout counter reached timeout limit */
      if(success == false || timeoutCntGen > 3) {
        /* Clear the receive data buffer */
        for(i = 0; i<6; i++) {
          nunchuk_data[i] = 0;
        }
        /* Brings motors to safe stop */
        /* Expected values from nunchuk for stopped (mid) position */
        nunchuk_data[0] = 127;
        nunchuk_data[1] = 128;
        timeoutFlgGen = 1;
        nunchukState = NUNCHUK_RECONNECTING;
        readStep = 0;
      }
      break;
  }
  /* Reset the timeout flag and counter if successful communication */
  if(success == true) {
    timeoutCntGen = 0;
    timeoutFlgGen = 0;
  }
  return nunchukState;
  //setScopeChannel(0, (int)nunchuk_data[0]);
  //setScopeChannel(1, (int)nunchuk_data[1]);
  //setScopeChannel(2, (int)nunchuk_data[5] & 1);
  //setScopeChannel(3, ((int)nunchuk_data[5] >> 1) & 1);
}
