/*
* This file is part of the hoverboard-firmware-hack project.
*
* Copyright (C) 2017-2018 Rene Hopf <renehopf@mac.com>
* Copyright (C) 2017-2018 Nico Stute <crinq@crinq.de>
* Copyright (C) 2017-2018 Niklas Fauth <niklas.fauth@kit.fail>
* Copyright (C) 2019-2020 Emanuel FERU <aerdronix@gmail.com>
*
* This program is free software: you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU General Public License
* along with this program.  If not, see <http://www.gnu.org/licenses/>.
*/

#include <stdio.h>
#include <stdlib.h> // for abs()
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "util.h"
#include "BLDC_controller.h"      /* BLDC's header file */
#include "rtwtypes.h"
#include "comms.h"
#include "control_safety.h"
#include "crc16.h"
#include "board_profile.h"
#include "board_safety.h"
#include "board_startup.h"
#include "config_store.h"
#include "power_output_runtime.h"
#include "transpotter_control.h"

#if defined(DEBUG_I2C_LCD) || defined(SUPPORT_LCD)
#include "hd44780.h"
#endif

HAL_StatusTypeDef SystemClock_Config(void);
static HAL_StatusTypeDef MX_IWDG_Init(void);
void iwdgRefresh(void);

//------------------------------------------------------------------------
// Global variables set externally
//------------------------------------------------------------------------
extern TIM_HandleTypeDef htim_left;
extern TIM_HandleTypeDef htim_right;
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc2;
extern volatile adc_buf_t adc_buffer;
#if defined(DEBUG_I2C_LCD) || defined(SUPPORT_LCD)
  extern LCD_PCF8574_HandleTypeDef lcd;
  extern uint8_t LCDerrorFlag;
#endif

extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

IWDG_HandleTypeDef hiwdg;

volatile uint8_t uart_buf[200];

// Matlab defines - from auto-code generation
//---------------
extern P    rtP_Left;                   /* Block parameters (auto storage) */
extern P    rtP_Right;                  /* Block parameters (auto storage) */
extern ExtY rtY_Left;                   /* External outputs */
extern ExtY rtY_Right;                  /* External outputs */
extern ExtU rtU_Left;                   /* External inputs */
extern ExtU rtU_Right;                  /* External inputs */
//---------------

extern uint8_t     inIdx;               // input index used for dual-inputs
extern uint8_t     inIdx_prev;
extern InputStruct input1[];            // input structure
extern InputStruct input2[];            // input structure

extern int16_t speedAvg;                // Average measured speed
extern int16_t speedAvgAbs;             // Average measured speed in absolute
extern volatile uint32_t timeoutCntGen; // Timeout counter for the General timeout (PPM, PWM, Nunchuk)
extern volatile uint8_t  timeoutFlgGen; // Timeout Flag for the General timeout (PPM, PWM, Nunchuk)
extern uint8_t timeoutFlgADC;           // Timeout Flag for for ADC Protection: 0 = OK, 1 = Problem detected (line disconnected or wrong ADC data)
extern uint8_t timeoutFlgSerial;        // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)

extern volatile int pwml;               // global variable for pwm left. -1000 to 1000
extern volatile int pwmr;               // global variable for pwm right. -1000 to 1000

extern uint8_t enable;                  // global variable for motor enable
extern uint8_t ctrlModReq;               // final control mode request

extern int16_t batVoltage;              // global variable for battery voltage

#if defined(SIDEBOARD_SERIAL_USART2)
extern SerialSideboard Sideboard_L;
#endif
#if defined(SIDEBOARD_SERIAL_USART3)
extern SerialSideboard Sideboard_R;
#endif
#if (defined(CONTROL_PPM_LEFT) && defined(DEBUG_SERIAL_USART3)) || (defined(CONTROL_PPM_RIGHT) && defined(DEBUG_SERIAL_USART2))
extern volatile uint16_t ppm_captured_value[PPM_NUM_CHANNELS+1];
#endif
#if (defined(CONTROL_PWM_LEFT) && defined(DEBUG_SERIAL_USART3)) || (defined(CONTROL_PWM_RIGHT) && defined(DEBUG_SERIAL_USART2))
extern volatile uint16_t pwm_captured_ch1_value;
extern volatile uint16_t pwm_captured_ch2_value;
#endif


//------------------------------------------------------------------------
// Global variables set here in main.c
//------------------------------------------------------------------------
uint8_t backwardDrive;
extern volatile uint32_t buzzerTimer;
volatile uint32_t main_loop_counter;
int16_t batVoltageCalib;         // global variable for calibrated battery voltage
int16_t board_temp_deg_c;        // global variable for calibrated temperature in degrees Celsius
int16_t left_dc_curr;            // global variable for Left DC Link current 
int16_t right_dc_curr;           // global variable for Right DC Link current
int16_t dc_curr;                 // global variable for Total DC Link current 
int16_t cmdL;                    // global variable for Left Command 
int16_t cmdR;                    // global variable for Right Command 

#ifdef ENABLE_ODOMETRY
extern int16_t odom_l;
extern int16_t odom_r;
#endif

//------------------------------------------------------------------------
// Local variables
//------------------------------------------------------------------------
#if defined(FEEDBACK_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART3)
typedef struct{
  uint16_t  start;
  int16_t   cmd1;
  int16_t   cmd2;
  int16_t   speedR_meas;
  int16_t   speedL_meas;
#ifdef ENABLE_ODOMETRY
  int16_t   wheelR_cnt;
  int16_t   wheelL_cnt;
#endif
  int16_t   left_dc_curr;    // Unit: 0.01 A (hoverboard_driver protocol)
  int16_t   right_dc_curr;   // Unit: 0.01 A (hoverboard_driver protocol)
  int16_t   batVoltage;
  int16_t   boardTemp;
  uint16_t  cmdLed;
  uint16_t  checksum;
} SerialFeedback;
#if defined(FEEDBACK_SERIAL_USART2)
static SerialFeedback Feedback_L;      // separate buffer per UART: DMA must not send a buffer being modified
#endif
#if defined(FEEDBACK_SERIAL_USART3)
static SerialFeedback Feedback_R;
#endif

/* Fill the feedback frame. Must only be called when the UART is ready to
 * transmit, otherwise the DMA source buffer could be modified while sent. */
static void feedbackPrepare(SerialFeedback *fb, uint16_t cmdLed) {
  fb->start        = (uint16_t)SERIAL_START_FRAME;
  fb->cmd1         = (int16_t)input1[inIdx].cmd;
  fb->cmd2         = (int16_t)input2[inIdx].cmd;
  fb->speedR_meas  = (int16_t)rtY_Right.n_mot;
  fb->speedL_meas  = (int16_t)rtY_Left.n_mot;
#ifdef ENABLE_ODOMETRY
  fb->wheelR_cnt   = (int16_t)odom_r;
  fb->wheelL_cnt   = (int16_t)odom_l;
#endif
  fb->left_dc_curr = (int16_t)left_dc_curr;
  fb->right_dc_curr= (int16_t)right_dc_curr;
  fb->batVoltage   = (int16_t)batVoltageCalib;
  fb->boardTemp    = (int16_t)board_temp_deg_c;
  fb->cmdLed       = cmdLed;
  fb->checksum     = crc16CcittFalse((const uint8_t *)fb, sizeof(*fb) - 2);
}

typedef struct{
  uint16_t  start;
  uint8_t   reason;
  uint8_t   checksum;
} SerialPoweroff;

/* Versioned diagnostics frame (firmware -> ROS2 driver). It is sent next to
 * the existing feedback frame, which keeps its layout unchanged. */
typedef struct{
  uint16_t  start;             // SERIAL_DIAG_FRAME
  uint8_t   version;           // SERIAL_DIAG_VERSION
  uint8_t   type;              // 0: diagnostics, 1: firmware info
  uint16_t  reset_reason;
  uint8_t   control_state;
  uint8_t   status_flags;
  uint16_t  command_age_ms;
  uint16_t  dma_restarts;
  uint16_t  foc_max_us;
  uint16_t  loop_max_us;
  uint32_t  uptime_ms;
  uint32_t  fault_flags;
  uint32_t  uart_errors;
  uint32_t  checksum_errors;
  uint32_t  firmware_version;
  uint16_t  diag_missed;
  uint16_t  checksum;
} SerialDiagnostics;

_Static_assert(sizeof(SerialDiagnostics) == 40, "SerialDiagnostics layout changed");

/* Diagnostics Tx is non-blocking: the frame is prepared when the UART is free
 * and sent with DMA, so the main loop is never delayed by it. */
#if defined(FEEDBACK_SERIAL_USART2)
static SerialDiagnostics diagTx_L;
static uint8_t diagPending_L = 0;
static uint8_t diagPendingType_L = 0;
#endif
#if defined(FEEDBACK_SERIAL_USART3)
static SerialDiagnostics diagTx_R;
static uint8_t diagPending_R = 0;
static uint8_t diagPendingType_R = 0;
#endif
static uint16_t diagMissedCount = 0;

/* Fill the diagnostics (type 0) or firmware info (type 1) frame */
static void fillDiagnostics(SerialDiagnostics *d, uint8_t type) {
  uint32_t age = HAL_GetTick() - lastValidCommandTick;

  *d = (SerialDiagnostics){0};
  d->start          = (uint16_t)SERIAL_DIAG_FRAME;
  d->version        = SERIAL_DIAG_VERSION;
  d->type           = type;
  d->reset_reason   = resetReason;
  d->control_state  = controlState;
  d->status_flags   = (enable ? DIAG_STATUS_ENABLED : 0)
                    | (controlState == 1 ? DIAG_STATUS_ARMED : 0)
                    | (controlTimeoutLatched ? DIAG_STATUS_TIMEOUT_LATCH : 0)
                    | (buttonInhibit ? DIAG_STATUS_BUTTON_INHIBIT : 0)
                    | ((timeoutFlgADC || timeoutFlgSerial || timeoutFlgGen) ? DIAG_STATUS_INPUT_TIMEOUT : 0)
                    | ((age > CONTROL_TIMEOUT_MS) ? DIAG_STATUS_CMD_STALE : 0);
  d->command_age_ms = (age > 0xFFFF) ? 0xFFFF : (uint16_t)age;
  d->dma_restarts   = (uartDmaRestartCount > 0xFFFF) ? 0xFFFF : (uint16_t)uartDmaRestartCount;
  d->foc_max_us     = focMaxUs;
  d->loop_max_us    = loopMaxUs;
  d->uptime_ms      = HAL_GetTick();
  /* Current faults only: cumulative statistics are in the counters below */
  d->fault_flags    = (rtY_Left.z_errCode ? DIAG_FAULT_LEFT_MOTOR : 0)
                    | (rtY_Right.z_errCode ? DIAG_FAULT_RIGHT_MOTOR : 0)
                    | (timeoutFlgADC ? DIAG_FAULT_ADC_TIMEOUT : 0)
                    | (timeoutFlgSerial ? DIAG_FAULT_SERIAL_TIMEOUT : 0)
                    | (timeoutFlgGen ? DIAG_FAULT_GENERAL_TIMEOUT : 0)
                    | (controlTimeoutLatched ? DIAG_FAULT_TIMEOUT_LATCH : 0)
                    | (uartDmaOverflowCount ? DIAG_FAULT_UART_DMA_OVF : 0)
                    | ((board_safety_first_cause() == BOARD_DIAG_CONFIG_INVALID) ? DIAG_FAULT_CONFIG_INVALID : 0);
  d->uart_errors     = uartErrorCount;
  d->checksum_errors = checksumErrorCount;
  d->firmware_version = FW_VERSION;
  d->diag_missed     = diagMissedCount;
  d->checksum        = crc16CcittFalse((const uint8_t *)d, sizeof(*d) - 2);
}

/* Request a diagnostics frame. It is sent as soon as the UART is free.
 * Firmware info (type 1) has priority over the periodic diagnostics. */
void sendDiagnostics(uint8_t type) {
  #if defined(FEEDBACK_SERIAL_USART2)
    if (!diagPending_L) {
      diagPending_L = 1;
      diagPendingType_L = type;
    } else if (type == 1) {
      diagPendingType_L = 1;
    } else if (diagMissedCount < 0xFFFF) {
      diagMissedCount++;
    }
  #endif
  #if defined(FEEDBACK_SERIAL_USART3)
    if (!diagPending_R) {
      diagPending_R = 1;
      diagPendingType_R = type;
    } else if (type == 1) {
      diagPendingType_R = 1;
    } else if (diagMissedCount < 0xFFFF) {
      diagMissedCount++;
    }
  #endif
}

/* Start the pending diagnostics transfers when the UARTs are idle.
 * The Tx buffers are only refilled when no DMA transfer is running. */
void diagnosticsService(void) {
  #if defined(FEEDBACK_SERIAL_USART2)
    if (diagPending_L && huart2.gState == HAL_UART_STATE_READY) {
      fillDiagnostics(&diagTx_L, diagPendingType_L);
      if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)&diagTx_L, sizeof(diagTx_L)) == HAL_OK) {
        diagPending_L = 0;
      }
    }
  #endif
  #if defined(FEEDBACK_SERIAL_USART3)
    if (diagPending_R && huart3.gState == HAL_UART_STATE_READY) {
      fillDiagnostics(&diagTx_R, diagPendingType_R);
      if (HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&diagTx_R, sizeof(diagTx_R)) == HAL_OK) {
        diagPending_R = 0;
      }
    }
  #endif
}

/* Send one poweroff frame. Waits at most 5 ms for a running DMA transfer to
 * finish (no new feedback frame is started during the shutdown), then sends. */
static void sendPoweroffFrame(UART_HandleTypeDef *huart, SerialPoweroff *status) {
  uint32_t start = HAL_GetTick();
  while (huart->gState != HAL_UART_STATE_READY && (HAL_GetTick() - start) < 5) { }
  if (huart->gState == HAL_UART_STATE_READY) {
    HAL_UART_Transmit(huart, (uint8_t *)status, sizeof(*status), 20);
  }
}

/* Send the poweroff reason to the ROS2 driver, best effort on each feedback UART. */
void sendPoweroffStatus(uint8_t reason) {
  SerialPoweroff status;
  status.start    = (uint16_t)SERIAL_POWEROFF_FRAME;
  status.reason   = reason;
  status.checksum = (uint8_t)(status.start ^ (status.start >> 8) ^ status.reason);

  #if defined(FEEDBACK_SERIAL_USART2)
    sendPoweroffFrame(&huart2, &status);
  #endif
  #if defined(FEEDBACK_SERIAL_USART3)
    sendPoweroffFrame(&huart3, &status);
  #endif
}
#else
void sendPoweroffStatus(uint8_t reason) {
  (void)reason;
}
void sendDiagnostics(uint8_t type) {
  (void)type;
}
#endif
#if defined(FEEDBACK_SERIAL_USART2)
static uint8_t sideboard_leds_L;
#endif
#if defined(FEEDBACK_SERIAL_USART3)
static uint8_t sideboard_leds_R;
#endif

#ifdef VARIANT_TRANSPOTTER
  uint8_t  nunchuk_connected;
  extern uint16_t setDistance;           // target distance in cm

  static uint8_t  checkRemote = 0;
  static uint16_t distance;
  static int32_t  steering;              // steering, scaled to [-1000, 1000]
  static int      distanceErr;  
  static int      lastDistance = 0;
  static uint16_t transpotter_counter = 0;
  static uint32_t timeout_lcd_tick = 0;
#endif

static int16_t    speed;                // local variable for speed. -1000 to 1000
#ifndef VARIANT_TRANSPOTTER
  static int16_t  steer;                // local variable for steering. -1000 to 1000
  static int16_t  steerRateFixdt;       // local fixed-point variable for steering rate limiter
  static int16_t  speedRateFixdt;       // local fixed-point variable for speed rate limiter
  static int32_t  steerFixdt;           // local fixed-point variable for steering low-pass filter
  static int32_t  speedFixdt;           // local fixed-point variable for speed low-pass filter
#endif

static uint32_t    buzzerTimer_prev = 0;
static uint32_t    armingBeepDeadline = 0;   // keep the async arming beep for a while
static uint32_t    focMaxTick = 0;           // 1 s window for the FOC duration maximum
static uint32_t    diagLastTick = 0;         // 2 Hz diagnostics period
#ifndef DISABLE_INACTIVITY_TIMEOUT
static uint32_t    inactivity_timeout_counter;
#endif
static MultipleTap MultipleTapBrake;    // define multiple tap functionality for the Brake pedal

static uint16_t rate = RATE; // Adjustable rate to support multiple drive modes on startup

#ifndef VARIANT_TRANSPOTTER
/* Motor arming state machine (see control_safety.c). It only allows the
 * motors to run after valid data AND a confirmed neutral command. */
static ControlSafety motorSafety;
#endif

#ifdef VARIANT_TRANSPOTTER
  #ifdef SUPPORT_LCD
  /* Integer replacement for LCD_WriteFloat: avoids the soft-float library in the main loop */
  static void LCD_WriteMeters(LCD_PCF8574_HandleTypeDef *lcd, uint32_t mm) {
    LCD_WriteNumber(lcd, mm / 1000, 10);
    LCD_WriteString(lcd, ".");
    uint16_t frac = (uint16_t)((mm % 1000) / 10);      // 2 decimals
    if (frac < 10) LCD_WriteString(lcd, "0");
    LCD_WriteNumber(lcd, frac, 10);
  }
  #endif
#endif

#ifdef MULTI_MODE_DRIVE
  static uint8_t drive_mode;
  static uint16_t max_speed;
#endif


/* Fence the current logical ARM intent before dropping the outputs, so an
 * in-flight request can never be applied after this revoke. */
static void revokeMoeIntent(void) {
  ArmIntent_New(&armIntent);
  PowerOutput_SetArmGeneration(ArmIntent_Current(&armIntent));
  PowerOutput_Revoke();
}

/* Safe terminal service mode for an invalid/ambiguous configuration.
 * Timers/ADC/FOC are not initialized, both bridges are forced off, and the
 * UARTs keep serving diagnostics, read-only dump and DISARM requests. */
static void configInvalidServiceLoop(void) {
  enable = 0;
  armRequested = 0;
  board_safety_latch(BOARD_DIAG_CONFIG_INVALID);
  TIM1->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  TIM8->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  TIM1->CCR1 = TIM1->CCR2 = TIM1->CCR3 = TIM1->CCR4 = 0;
  TIM8->CCR1 = TIM8->CCR2 = TIM8->CCR3 = TIM8->CCR4 = 0;

  inputControlRxBegin();
  sendDiagnostics(0);
  sendArmStateIfChanged();
  uint32_t lastDiag = HAL_GetTick();
  uint32_t lastLed = HAL_GetTick();
  uint8_t ledOn = 0;
  for (;;) {
    iwdgRefresh();
    #if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
    if (usart2_rx_error)   { usart2_rx_recover(); }
    if (usart2_rx_pending) { usart2_rx_pending = 0; usart2_rx_check(); }
    #endif
    #if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
    if (usart3_rx_error)   { usart3_rx_recover(); }
    if (usart3_rx_pending) { usart3_rx_pending = 0; usart3_rx_check(); }
    #endif
    #if defined(DEBUG_SERIAL_PROTOCOL)
    process_debug();
    #endif
    /* Never leave the disabled state even if a command was parsed. */
    armRequested = 0;
    enable = 0;
    uint32_t now = HAL_GetTick();
    if ((uint32_t)(now - lastDiag) >= 500u) {
      lastDiag = now;
      sendDiagnostics(0);
    }
    if ((uint32_t)(now - lastLed) >= 500u) {
      lastLed = now;
      ledOn = (uint8_t)(ledOn ? 0u : 1u);
      HAL_GPIO_WritePin(LED_PORT, LED_PIN, ledOn ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    sendArmStateIfChanged();
    armStatusService();
    #if defined(FEEDBACK_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART3)
    diagnosticsService();
    #endif
    HAL_Delay(5);
  }
}

int main(void) {

  HAL_Init();
  /* Safe GPIO before any alternate function, and MOE/AOE forced off. */
  board_startup_early_inhibit();
  board_safety_init();
  ArmIntent_Init(&armIntent);
  readResetReason();        // capture and clear the reset cause before anything else
  __HAL_RCC_AFIO_CLK_ENABLE();
  HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
  /* System interrupt init*/
  /* MemoryManagement_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(MemoryManagement_IRQn, 0, 0);
  /* BusFault_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(BusFault_IRQn, 0, 0);
  /* UsageFault_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(UsageFault_IRQn, 0, 0);
  /* SVCall_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SVCall_IRQn, 0, 0);
  /* DebugMonitor_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DebugMonitor_IRQn, 0, 0);
  /* PendSV_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(PendSV_IRQn, 0, 0);
  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

  if (SystemClock_Config() != HAL_OK ||
      !board_startup_clock_verify() ||
      !board_startup_systick_verify() ||
      !board_startup_tick_verify()) {
    board_startup_fail(BOARD_DIAG_CLOCK_INIT);
  }

  /* Enable the DWT cycle counter (used to measure the FOC interrupt duration) */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  focBudgetCycles = SystemCoreClock / PWM_FREQ;   // FOC interrupt time budget in CPU cycles

  /* Independent watchdog: reset the board if the firmware hangs. The
   * configuration is verified by readback before anything else runs. */
  if (MX_IWDG_Init() != HAL_OK || !board_startup_watchdog_verify()) {
    board_startup_fail(BOARD_DIAG_WATCHDOG_INIT);
  }
  if (!board_startup_profile_verify()) {
    board_startup_fail(BOARD_DIAG_PROFILE_MISMATCH);
  }
  if (!board_startup_power_verify()) {
    board_startup_fail(BOARD_DIAG_POWER_UNSTABLE);
  }

  HAL_Delay(STARTUP_DELAY_MS); // Wait to prevent spurious power-on when MCU is briefly back-powered (e.g. via UART). If the supply disappears, the MCU will simply lose power and not latch on.
  if (!board_startup_power_verify()) {          // re-check after the delay
    board_startup_fail(BOARD_DIAG_POWER_UNSTABLE);
  }

  __HAL_RCC_DMA1_CLK_DISABLE();
  MX_GPIO_Init();
  board_startup_power_hold();   // power latch only; the bridges stay inhibited
  if (!board_startup_power_verify()) {          // re-check after the latch engaged
    board_startup_fail(BOARD_DIAG_POWER_UNSTABLE);
  }
  BLDC_Init();         // BLDC Controller Init (sets the default limits)
  Input_Lim_Init();    // Input Limitations Init
  Input_Init();        // Input Init (UART/PPM/PWM, no EEPROM)
  if (!board_startup_power_verify()) {          // never read EEPROM after a dip
    board_startup_fail(BOARD_DIAG_POWER_UNSTABLE);
  }
  if (!configLoad()) { // EEPROM read is separate from Input_Init
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("CONFIG_INVALID: EEPROM read failed, outputs stay inhibited\r\n");
    #endif
    configInvalidServiceLoop();
  }
  MX_TIM_Init();
  PowerOutput_Init();   // single MOE owner; timers are configured with MOE=0
  MX_BridgeGPIO_AF_Init();   // connect the bridge pins only after the protective fields
  MX_ADC1_Init();
  MX_ADC2_Init();

  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  printf("Firmware %u.%u.%u (%s), reset reason: 0x%04X\r\n",
         FW_VERSION_MAJOR, FW_VERSION_MINOR, FW_VERSION_PATCH, GIT_COMMIT, resetReason);
  #endif

  HAL_ADC_Start(&hadc1);
  HAL_ADC_Start(&hadc2);

  poweronMelody();
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);
  
  int32_t board_temp_adcFixdt = adc_buffer.temp << 16;  // Fixed-point filter output initialized with current ADC converted to fixed-point
  int16_t board_temp_adcFilt  = adc_buffer.temp;

  #ifdef MULTI_MODE_DRIVE
    if (adc_buffer.l_tx2 > input1[0].min + 50 && adc_buffer.l_rx2 > input2[0].min + 50) {
      drive_mode = 2;
      max_speed = MULTI_MODE_DRIVE_M3_MAX;
      rate = MULTI_MODE_DRIVE_M3_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M3_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M3_I_MOT_MAX * A2BIT_CONV) << 4;
    } else if (adc_buffer.l_tx2 > input1[0].min + 50) {
      drive_mode = 1;
      max_speed = MULTI_MODE_DRIVE_M2_MAX;
      rate = MULTI_MODE_DRIVE_M2_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M2_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M2_I_MOT_MAX * A2BIT_CONV) << 4;
    } else {
      drive_mode = 0;
      max_speed = MULTI_MODE_DRIVE_M1_MAX;
      rate = MULTI_MODE_DRIVE_M1_RATE;
      rtP_Left.n_max = rtP_Right.n_max = MULTI_MODE_M1_N_MOT_MAX << 4;
      rtP_Left.i_max = rtP_Right.i_max = (MULTI_MODE_M1_I_MOT_MAX * A2BIT_CONV) << 4;
    }

    printf("Drive mode %i selected: max_speed:%i acc_rate:%i \r\n", drive_mode, max_speed, rate);
  #endif

  #ifndef DISABLE_BUTTON
  // Loop until button is released (with timeout so a stuck button cannot block the startup)
  int iButtonTimeout = 0;
  while(HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) && iButtonTimeout++ < 500) {
    iwdgRefresh();
    HAL_Delay(10);
  }
  #endif

  #ifdef MULTI_MODE_DRIVE
    // Wait until triggers are released. Exit if timeout elapses (to unblock if the inputs are not calibrated)
    int iTimeout = 0;
    while((adc_buffer.l_rx2 + adc_buffer.l_tx2) >= (input1[0].min + input2[0].min) && iTimeout++ < 300) {
      iwdgRefresh();
      HAL_Delay(10);
    }
  #endif

  #ifndef VARIANT_TRANSPOTTER
  ControlSafety_Init(&motorSafety);
  #endif
  /* All early checks passed: allow the normal arming path to drive outputs.
   * Any latched reason keeps the image inhibited for its whole lifetime. */
  if (!board_safety_authorize_startup() && !board_safety_image_is_diagnostic()) {
    board_startup_fail(BOARD_DIAG_OUTPUT_INHIBIT);
  }
  /* Firmware info is requested here, after all the blocking startup
   * operations (melody, ...), so it is not overwritten by the periodic
   * diagnostics before being sent. */
  sendDiagnostics(1);
  diagLastTick = HAL_GetTick();
  /* Explicit control-RX boundary: commands from the startup phase are
   * discarded and the permission state starts clean. */
  inputControlRxBegin();
  lastMainLoopTick = HAL_GetTick();
  while(1) {
    iwdgRefresh();                      // reload the watchdog in every pass of the main loop

    /* Runtime supply qualification: latch a dip (also detected per-frame in
     * the FOC interrupt) and drop the bridge permission immediately. */
    if (!board_startup_power_verify() || !board_startup_power_is_ok()) {
      board_safety_latch(BOARD_DIAG_POWER_UNSTABLE);
      revokeMoeIntent();
    }

    // Process USART Rx data in the main loop (the IDLE ISR only flags it)
    #if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
    if (usart2_rx_error)   { usart2_rx_recover(); }
    if (usart2_rx_pending) { usart2_rx_pending = 0; usart2_rx_check(); }
    #endif
    #if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
    if (usart3_rx_error)   { usart3_rx_recover(); }
    if (usart3_rx_pending) { usart3_rx_pending = 0; usart3_rx_check(); }
    #endif

    if (buzzerTimer - buzzerTimer_prev > 16*DELAY_IN_MAIN_LOOP) {   // 1 ms = 16 ticks buzzerTimer

    uint32_t loopT0 = DWT->CYCCNT;        // main loop duration measurement
    lastMainLoopTick = HAL_GetTick();     // main loop is alive: checked by the FOC interrupt
    armStatusService();                  // ARM acknowledgement has priority over feedback/diagnostics
    readCommand();                       // Read Command: input1[inIdx].cmd, input2[inIdx].cmd
    calcAvgSpeed();                       // Calculate average measured speed: speedAvg, speedAvgAbs

    #ifndef VARIANT_TRANSPOTTER
      // ####### MOTOR ARMING: delegated to the control_safety state machine #######
      uint8_t inputTimeout = timeoutFlgADC || timeoutFlgSerial || timeoutFlgGen;
      uint8_t cmdStale     = ((HAL_GetTick() - lastValidCommandTick) > CONTROL_TIMEOUT_MS);
      uint8_t errCode      = (rtY_Left.z_errCode || rtY_Right.z_errCode) ? 1 : 0;

      /* Do not keep a neutral confirmation from before a gap / error / button press */
      if (cmdStale || inputTimeout || errCode || buttonInhibit) {
        resetNeutralConfirmation();
      }

      /* Current blocking conditions revoke the permission immediately */
      if (errCode || buttonInhibit || cmdStale || inputTimeout) {
        armRequested = 0;
        revokeMoeIntent();
      }
      /* The emergency latch revokes on its rising edge only: it stays active
       * until a neutral re-arm, which must still be possible. */
      static uint8_t latchPrev = 0;
      if (controlTimeoutLatched && !latchPrev) {
        armRequested = 0;
        revokeMoeIntent();
      }
      latchPrev = controlTimeoutLatched;

      /* A control-mode change cancels a pending enable. */
      static uint8_t ctrlModPrev = 0xFF;
      if (ctrlModReq != ctrlModPrev) {
        ctrlModPrev = ctrlModReq;
        armRequested = 0;
        revokeMoeIntent();
      }

      ControlSafetyInput safeIn;
      safeIn.nowMs          = HAL_GetTick();
      safeIn.inputValid     = !inputTimeout;
      safeIn.commandFresh   = !cmdStale;
      safeIn.errCode        = errCode;
      safeIn.buttonInhibit  = buttonInhibit;
      safeIn.timeoutLatched = controlTimeoutLatched;
      safeIn.motorEnabled   = enable;
      safeIn.neutralFrames  = consecutiveNeutralFrames;
      safeIn.neutralStartMs = neutralStartTick;
      #if defined(REQUIRE_EXPLICIT_ARM)
      safeIn.armAllowed     = armRequested && config_store_arm_allowed();
      #else
      safeIn.armAllowed     = config_store_arm_allowed();
      #endif

      ControlSafetyOutput safeOut = ControlSafety_Update(&motorSafety, &safeIn);
      controlState = (uint8_t)safeOut.state;

      if (safeOut.resetNeutral) {
        resetNeutralConfirmation();       // a new latch appeared: discard the old confirmation
      }
      if (safeOut.rearmed) {
        controlTimeoutLatched = 0;        // re-armed after neutral
        latchPrev = 0;                    // a new latch right after arming is a new edge
        /* Reset the whole command chain and set the outputs atomically
         * BEFORE enabling the motors. */
        steerRateFixdt = 0;
        speedRateFixdt = 0;
        steerFixdt     = 0;
        speedFixdt     = 0;
        setMotorCommands(0, 0);
        beepCount(2, 4, 1);                // async 2 beeps, played by the FOC buzzer
        armingBeepDeadline = HAL_GetTick() + 700;
        #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("-- Motors enabled --\r\n");
        #endif
      }
      /* The output-inhibit latch is the last word: a diagnostic image can
       * never enable the bridges, whatever ARM state was requested. */
      enable = (uint8_t)board_safety_allow_enable(safeOut.armed);
      /* Publish or revoke the MOE request. Request is idempotent; the FOC
       * interrupt is the only place that may raise MOE. Every variant gets
       * an intent: an explicit ARM command or the rising enable edge. */
      ArmIntent_OnEnable(&armIntent, enable);
      PowerOutput_SetArmGeneration(ArmIntent_Current(&armIntent));
      if (enable) {
        PowerOutput_Request();
      } else {
        PowerOutput_Revoke();
      }
      sendArmStateIfChanged();            // report arm state changes to the ROS2 driver

      // ####### VARIANT_HOVERCAR #######
      #if defined(VARIANT_HOVERCAR) || defined(VARIANT_SKATEBOARD) || defined(ELECTRIC_BRAKE_ENABLE)
        uint16_t speedBlend;                                        // Calculate speed Blend, a number between [0, 1] in fixdt(0,16,15)
        speedBlend = (uint16_t)(((CLAMP(speedAvgAbs,10,60) - 10) << 15) / 50); // speedBlend [0,1] is within [10 rpm, 60rpm]
      #endif

      #ifdef STANDSTILL_HOLD_ENABLE
        standstillHold();                                           // Apply Standstill Hold functionality. Only available and makes sense for VOLTAGE or TORQUE Mode
      #endif

      #ifdef VARIANT_HOVERCAR
      if (inIdx == CONTROL_ADC) {                                   // Only use use implementation below if pedals are in use (ADC input)
        if (speedAvgAbs < 60) {                                     // Check if Hovercar is physically close to standstill to enable Double tap detection on Brake pedal for Reverse functionality
          multipleTapDet(input1[inIdx].cmd, HAL_GetTick(), &MultipleTapBrake); // Brake pedal in this case is "input1" variable
        }

        if (input1[inIdx].cmd > 30) {                               // If Brake pedal (input1) is pressed, bring to 0 also the Throttle pedal (input2) to avoid "Double pedal" driving
          input2[inIdx].cmd = (int16_t)((input2[inIdx].cmd * speedBlend) >> 15);
          cruiseControl((uint8_t)rtP_Left.b_cruiseCtrlEna);         // Cruise control deactivated by Brake pedal if it was active
        }
      }
      #endif

      #ifdef ELECTRIC_BRAKE_ENABLE
        electricBrake(speedBlend, MultipleTapBrake.b_multipleTap);  // Apply Electric Brake. Only available and makes sense for TORQUE Mode
      #endif

      #ifdef VARIANT_HOVERCAR
      if (inIdx == CONTROL_ADC) {                                   // Only use use implementation below if pedals are in use (ADC input)
        if (speedAvg > 0) {                                         // Make sure the Brake pedal is opposite to the direction of motion AND it goes to 0 as we reach standstill (to avoid Reverse driving by Brake pedal) 
          input1[inIdx].cmd = (int16_t)((-input1[inIdx].cmd * speedBlend) >> 15);
        } else {
          input1[inIdx].cmd = (int16_t)(( input1[inIdx].cmd * speedBlend) >> 15);
        }
      }
      #endif

      #ifdef VARIANT_SKATEBOARD
        if (input2[inIdx].cmd < 0) {                                // When Throttle is negative, it acts as brake. This condition is to make sure it goes to 0 as we reach standstill (to avoid Reverse driving) 
          if (speedAvg > 0) {                                       // Make sure the braking is opposite to the direction of motion
            input2[inIdx].cmd  = (int16_t)(( input2[inIdx].cmd * speedBlend) >> 15);
          } else {
            input2[inIdx].cmd  = (int16_t)((-input2[inIdx].cmd * speedBlend) >> 15);
          }
        }
      #endif

      // ####### LOW-PASS FILTER #######
      rateLimiter16(input1[inIdx].cmd, rate, &steerRateFixdt);
      rateLimiter16(input2[inIdx].cmd, rate, &speedRateFixdt);
      filtLowPass32(steerRateFixdt >> 4, FILTER, &steerFixdt);
      filtLowPass32(speedRateFixdt >> 4, FILTER, &speedFixdt);
      steer = (int16_t)(steerFixdt >> 16);  // convert fixed-point to integer
      speed = (int16_t)(speedFixdt >> 16);  // convert fixed-point to integer

      // ####### VARIANT_HOVERCAR #######
      #ifdef VARIANT_HOVERCAR
      if (inIdx == CONTROL_ADC) {               // Only use use implementation below if pedals are in use (ADC input)

        #ifdef MULTI_MODE_DRIVE
        if (speed >= max_speed) {
          speed = max_speed;
        }
        #endif

        if (!MultipleTapBrake.b_multipleTap) {  // Check driving direction
          speed = steer + speed;                // Forward driving: in this case steer = Brake, speed = Throttle
        } else {
          speed = steer - speed;                // Reverse driving: in this case steer = Brake, speed = Throttle
        }
        steer = 0;                              // Do not apply steering to avoid side effects if STEER_COEFFICIENT is NOT 0
      }
      #endif

      #if defined(TANK_STEERING) && !defined(VARIANT_HOVERCAR) && !defined(VARIANT_SKATEBOARD) 
        // Tank steering (no mixing)
        cmdL = steer; 
        cmdR = speed;
      #else 
        // ####### MIXER #######
        mixerFcn((int16_t)((int32_t)speed * 16), (int16_t)((int32_t)steer * 16), &cmdR, &cmdL);   // This function implements the equations above
      #endif


      // ####### SET OUTPUTS (if the target change is less than +/- 100) #######
      int16_t outR, outL;
      #ifdef INVERT_R_DIRECTION
        outR = cmdR;
      #else
        outR = -cmdR;
      #endif
      #ifdef INVERT_L_DIRECTION
        outL = -cmdL;
      #else
        outL = cmdL;
      #endif
      setMotorCommands(outL, outR);
    #endif

    #ifdef VARIANT_TRANSPOTTER
      /* Emergency control timeout: the analog input is sampled continuously,
       * so re-arm after 1 s of zero output instead of waiting for a packet. */
      static uint32_t latchClearTick = 0;
      if (controlTimeoutLatched) {
        enable = 0;
        setMotorCommands(0, 0);
        if (latchClearTick == 0) {
          latchClearTick = HAL_GetTick();
        } else if (HAL_GetTick() - latchClearTick >= 1000) {
          controlTimeoutLatched = 0;
          latchClearTick = 0;
        }
      } else {
        latchClearTick = 0;
      }

      distance    = CLAMP(input1[inIdx].cmd - 180, 0, 4095);
      steering    = ((int32_t)input2[inIdx].cmd - 2048) * 1000 / 2048;          // [-1000, 1000]
      int32_t distanceTarget = (int32_t)setDistance * 1345 / 100;               // setDistance is in cm
      distanceErr = (int)distance - distanceTarget;

      if (nunchuk_connected == 0) {
        /* Integer version of: cmd = cmd * 0.8 + CLAMP(err +/- steer*|err|*ROT_P) * -0.2 */
        int32_t rotTerm = ((steering * MAX(ABS(distanceErr), 50)) / 1000) * ((int32_t)(ROT_P * 10)) / 10;
        int32_t clampL  = CLAMP((int32_t)distanceErr + rotTerm, -850, 850);
        int32_t clampR  = CLAMP((int32_t)distanceErr - rotTerm, -850, 850);
        cmdL = (int16_t)((cmdL * 4 - clampL) / 5);
        cmdR = (int16_t)((cmdR * 4 - clampR) / 5);
        /* Same decision as before, but in a portable, tested function. */
        TranspotterControlInput tci;
        tci.distanceErr           = distanceErr;
        tci.timeoutGen            = timeoutFlgGen ? 1 : 0;
        tci.buttonInhibit         = buttonInhibit ? 1 : 0;
        tci.controlTimeoutLatched = controlTimeoutLatched ? 1 : 0;
        TranspotterControlOutput tco;
        Transpotter_Evaluate(&tci, &tco);

        enable = Transpotter_NextEnable((uint8_t)enable, &tco);
        if (!config_store_arm_allowed()) enable = 0;
        if (tco.applyMotion) {
          int16_t tpR, tpL;
          #ifdef INVERT_R_DIRECTION
            tpR = cmdR;
          #else
            tpR = -cmdR;
          #endif
          #ifdef INVERT_L_DIRECTION
            tpL = -cmdL;
          #else
            tpL = cmdL;
          #endif
          setMotorCommands(tpL, tpR);

          if (checkRemote) {
            if (!HAL_GPIO_ReadPin(LED_PORT, LED_PIN)) {
              //enable = 1;
            } else {
              enable = 0;
            }
          }
        }
        timeoutCntGen = 0;
        timeoutFlgGen = 0;
      }

      if (timeoutFlgGen) {
        setMotorCommands(0, 0);
        enable = 0;
        nunchuk_connected = 0;
        /* Update the LCD at most once per second, without blocking the main loop */
        if (HAL_GetTick() - timeout_lcd_tick >= 1000) {
          timeout_lcd_tick = HAL_GetTick();
          #ifdef SUPPORT_LCD
            LCD_SetLocation(&lcd,  0, 0); LCD_WriteString(&lcd, "Len:");
            LCD_SetLocation(&lcd,  8, 0); LCD_WriteString(&lcd, "m(");
            LCD_SetLocation(&lcd, 14, 0); LCD_WriteString(&lcd, "m)");
          #endif
        }
      }

      if ((int32_t)distance - distanceTarget > 672 && (int32_t)lastDistance - distanceTarget > 672) { // Error, robot too far away! (0.5 m)
        enable = 0;
        beepLong(5);
        #ifdef SUPPORT_LCD
          LCD_ClearDisplay(&lcd);
          HAL_Delay(5);
          LCD_SetLocation(&lcd, 0, 0); LCD_WriteString(&lcd, "Emergency Off!");
          LCD_SetLocation(&lcd, 0, 1); LCD_WriteString(&lcd, "Keeper too fast.");
        #endif
        poweroff(POWEROFF_REASON_ERROR);
      }

      #ifdef SUPPORT_NUNCHUK
        if (transpotter_counter % 500 == 0) {
          if (nunchuk_connected == 0 && enable == 0) {
              if(Nunchuk_Read() == NUNCHUK_CONNECTED) {
                #ifdef SUPPORT_LCD
                  LCD_SetLocation(&lcd, 0, 0); LCD_WriteString(&lcd, "Nunchuk Control");
                #endif
                nunchuk_connected = 1;
	      }
	    } else {
              nunchuk_connected = 0;
	    }
          }
        }   
      #endif

      #ifdef SUPPORT_LCD
        if (transpotter_counter % 100 == 0) {
          if (LCDerrorFlag == 1 && enable == 0) {

          } else {
            if (nunchuk_connected == 0) {
              LCD_SetLocation(&lcd,  4, 0); LCD_WriteMeters(&lcd, (uint32_t)distance * 1000 / 1345);
              LCD_SetLocation(&lcd, 10, 0); LCD_WriteMeters(&lcd, (uint32_t)setDistance * 10);
            }
            LCD_SetLocation(&lcd,  4, 1); LCD_WriteNumber(&lcd, (unsigned long)batVoltage, 10); LCD_WriteString(&lcd, ".0");
            // LCD_SetLocation(&lcd, 11, 1); LCD_WriteFloat(&lcd,MAX(ABS(currentR), ABS(currentL)),2);
          }
        }
      #endif
      if (buttonInhibit || controlTimeoutLatched) {   // never drive during a button sequence or an emergency timeout
        setMotorCommands(0, 0);
        enable = 0;
      }

      /* Connect the analog automaton to the common MOE owner. A rising enable
       * is a new logical ARM intent; a falling one is fenced. */
      ArmIntent_OnEnable(&armIntent, enable);
      PowerOutput_SetArmGeneration(ArmIntent_Current(&armIntent));
      if (enable) {
        PowerOutput_Request();
      } else {
        PowerOutput_Revoke();
      }
      transpotter_counter++;
    #endif

    // ####### SIDEBOARDS HANDLING #######
    #if defined(SIDEBOARD_SERIAL_USART2)
      sideboardSensors((uint8_t)Sideboard_L.sensors);
    #endif
    #if defined(FEEDBACK_SERIAL_USART2)
      sideboardLeds(&sideboard_leds_L);
    #endif
    #if defined(SIDEBOARD_SERIAL_USART3)
      sideboardSensors((uint8_t)Sideboard_R.sensors);
    #endif
    #if defined(FEEDBACK_SERIAL_USART3)
      sideboardLeds(&sideboard_leds_R);
    #endif
    

    // ####### CALC BOARD TEMPERATURE #######
    filtLowPass32(adc_buffer.temp, TEMP_FILT_COEF, &board_temp_adcFixdt);
    board_temp_adcFilt  = (int16_t)(board_temp_adcFixdt >> 16);  // convert fixed-point to integer
    board_temp_deg_c    = (TEMP_CAL_HIGH_DEG_C - TEMP_CAL_LOW_DEG_C) * (board_temp_adcFilt - TEMP_CAL_LOW_ADC) / (TEMP_CAL_HIGH_ADC - TEMP_CAL_LOW_ADC) + TEMP_CAL_LOW_DEG_C;

    // ####### CALC CALIBRATED BATTERY VOLTAGE #######
    batVoltageCalib = batVoltage * BAT_CALIB_REAL_VOLTAGE / BAT_CALIB_ADC;

    // ####### CALC DC LINK CURRENT #######
    left_dc_curr  = -(rtU_Left.i_DCLink * 100) / A2BIT_CONV;   // Left DC Link Current * 100 
    right_dc_curr = -(rtU_Right.i_DCLink * 100) / A2BIT_CONV;  // Right DC Link Current * 100
    dc_curr       = left_dc_curr + right_dc_curr;            // Total DC Link Current * 100

    // ####### DEBUG SERIAL OUT #######
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
      if (main_loop_counter % 25 == 0) {    // Send data periodically every 125 ms      
        #if defined(DEBUG_SERIAL_PROTOCOL)
          process_debug();
        #else
          printf("in1:%i in2:%i cmdL:%i cmdR:%i BatADC:%i BatV:%i TempADC:%i Temp:%i \r\n",
            input1[inIdx].raw,        // 1: INPUT1
            input2[inIdx].raw,        // 2: INPUT2
            cmdL,                     // 3: output command: [-1000, 1000]
            cmdR,                     // 4: output command: [-1000, 1000]
            adc_buffer.batt1,         // 5: for battery voltage calibration
            batVoltageCalib,          // 6: for verifying battery voltage calibration
            board_temp_adcFilt,       // 7: for board temperature calibration
            board_temp_deg_c);        // 8: for verifying board temperature calibration
        #endif
      }
    #endif

    // ####### FEEDBACK SERIAL OUT #######
    #if defined(FEEDBACK_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART3)
      if ((uint32_t)(HAL_GetTick() - diagLastTick) >= 500) {  // Diagnostics 2 Hz, tick based
        diagLastTick = HAL_GetTick();
        sendDiagnostics(0);
      }
      if (main_loop_counter % 2 == 0) {    // Send data periodically every 10 ms
        #if defined(FEEDBACK_SERIAL_USART2)
          /* Check the UART state (not the DMA counter): the buffer can only be
           * modified again once the previous DMA transfer is finished. */
          if (huart2.gState == HAL_UART_STATE_READY) {
            feedbackPrepare(&Feedback_L, (uint16_t)sideboard_leds_L);
            HAL_UART_Transmit_DMA(&huart2, (uint8_t *)&Feedback_L, sizeof(Feedback_L));
          }
        #endif
        #if defined(FEEDBACK_SERIAL_USART3)
          if (huart3.gState == HAL_UART_STATE_READY) {
            feedbackPrepare(&Feedback_R, (uint16_t)sideboard_leds_R);
            HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&Feedback_R, sizeof(Feedback_R));
          }
        #endif
      }
    #endif

    // ####### POWEROFF BY POWER-BUTTON #######
    poweroffPressCheck();

    // ####### BEEP AND EMERGENCY POWEROFF #######
    if (TEMP_POWEROFF_ENABLE && board_temp_deg_c >= TEMP_POWEROFF && speedAvgAbs < 20){  // poweroff before mainboard burns OR low bat 3
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Powering off, temperature is too high\r\n");
      #endif
      poweroff(POWEROFF_REASON_TEMPERATURE);
    } else if ( BAT_DEAD_ENABLE && batVoltage < BAT_DEAD && speedAvgAbs < 20){
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Powering off, battery voltage is too low\r\n");
      #endif
      poweroff(POWEROFF_REASON_BATTERY);
    } else if (rtY_Left.z_errCode || rtY_Right.z_errCode) {                                           // 1 beep (low pitch): Motor error, disable motors
      enable = 0;
      beepCount(1, 24, 1);
    } else if (timeoutFlgADC) {                                                                       // 2 beeps (low pitch): ADC timeout
      beepCount(2, 24, 1);
    } else if (timeoutFlgSerial) {                                                                    // 3 beeps (low pitch): Serial timeout
      beepCount(3, 24, 1);
    } else if (timeoutFlgGen) {                                                                       // 4 beeps (low pitch): General timeout (PPM, PWM, Nunchuk)
      beepCount(4, 24, 1);
    } else if (TEMP_WARNING_ENABLE && board_temp_deg_c >= TEMP_WARNING) {                             // 5 beeps (low pitch): Mainboard temperature warning
      beepCount(5, 24, 1);
    } else if (BAT_LVL1_ENABLE && batVoltage < BAT_LVL1) {                                            // 1 beep fast (medium pitch): Low bat 1
      beepCount(0, 10, 6);
    } else if (BAT_LVL2_ENABLE && batVoltage < BAT_LVL2) {                                            // 1 beep slow (medium pitch): Low bat 2
      beepCount(0, 10, 30);
    } else if (BEEPS_BACKWARD && (((cmdR < -50 || cmdL < -50) && speedAvg < 0) || MultipleTapBrake.b_multipleTap)) { // 1 beep fast (high pitch): Backward spinning motors
      beepCount(0, 5, 1);
      backwardDrive = 1;
    } else if (HAL_GetTick() >= armingBeepDeadline) {  // do not beep (unless the arming beep is still playing)
      beepCount(0, 0, 0);
      backwardDrive = 0;
    }


    #ifndef DISABLE_INACTIVITY_TIMEOUT
    inactivity_timeout_counter++;

    // ####### INACTIVITY TIMEOUT #######
    if (abs(cmdL) > 50 || abs(cmdR) > 50) {
      inactivity_timeout_counter = 0;
    }

    #if defined(CRUISE_CONTROL_SUPPORT) || defined(STANDSTILL_HOLD_ENABLE)
      if ((abs(rtP_Left.n_cruiseMotTgt)  > 50 && rtP_Left.b_cruiseCtrlEna) || 
          (abs(rtP_Right.n_cruiseMotTgt) > 50 && rtP_Right.b_cruiseCtrlEna)) {
        inactivity_timeout_counter = 0;
      }
    #endif

    if (inactivity_timeout_counter > (INACTIVITY_TIMEOUT * 60 * 1000) / (DELAY_IN_MAIN_LOOP + 1)) {  // rest of main loop needs maybe 1ms
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Powering off, wheels were inactive for too long\r\n");
      #endif
      poweroff(POWEROFF_REASON_INACTIVITY);
    }
    #endif


    /* FOC duration diagnostic: maximum over a 1 s window */
    if (HAL_GetTick() - focMaxTick >= 1000) {
      focMaxTick = HAL_GetTick();
      __disable_irq();                      // atomic snapshot/reset of the ISR maximum
      uint32_t maxCyc  = focMaxCycles;
      uint32_t peakCyc = focPeakCycles;
      uint32_t loopCyc = loopMaxCycles;
      focMaxCycles = 0;
      loopMaxCycles = 0;
      __enable_irq();
      focMaxUs  = (uint16_t)(maxCyc  / (SystemCoreClock / 1000000U));
      focPeakUs = (uint16_t)(peakCyc / (SystemCoreClock / 1000000U));
      loopMaxUs = (uint16_t)(loopCyc / (SystemCoreClock / 1000000U));
    }

    // HAL_GPIO_TogglePin(LED_PORT, LED_PIN);                 // This is to measure the main() loop duration with an oscilloscope connected to LED_PIN
    // Update states
    #if defined(FEEDBACK_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART3)
    diagnosticsService();                // send pending diagnostics when the UART is free (feedback has priority)
    #endif
    uint32_t loopDt = DWT->CYCCNT - loopT0;
    if (loopDt > loopMaxCycles) loopMaxCycles = loopDt;
    inIdx_prev = inIdx;
    buzzerTimer_prev = buzzerTimer;
    main_loop_counter++;
    }
  }
}


// ===========================================================
/** Independent watchdog configuration
 * Timeout ~6.5 s (LSI 40 kHz / 64, reload 4095; ~4.4 s worst case with the
 * LSI tolerance). It is refreshed in the main loop and during the long
 * blocking operations (calibration, poweroff, ...). A FOC interrupt hung
 * inside its handler cannot be preempted, so the watchdog is its only recovery.
 */
void iwdgRefresh(void) {
  HAL_IWDG_Refresh(&hiwdg);
}

static HAL_StatusTypeDef MX_IWDG_Init(void) {
  __HAL_DBGMCU_FREEZE_IWDG();                  // stop counting when the core is halted by the debugger
  hiwdg.Instance       = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_64;
  hiwdg.Init.Reload    = 4095;
  return HAL_IWDG_Init(&hiwdg);
}

// ===========================================================
/** System Clock Configuration
*/
HAL_StatusTypeDef SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct;
  RCC_ClkInitTypeDef RCC_ClkInitStruct;
  RCC_PeriphCLKInitTypeDef PeriphClkInit;

  /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) return HAL_ERROR;

  /**Initializes the CPU, AHB and APB busses clocks
    */
  RCC_ClkInitStruct.ClockType           = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource        = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider       = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider      = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider      = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) return HAL_ERROR;

  PeriphClkInit.PeriphClockSelection    = RCC_PERIPHCLK_ADC;
  // PeriphClkInit.AdcClockSelection    = RCC_ADCPCLK2_DIV8;  // 8 MHz
  PeriphClkInit.AdcClockSelection       = RCC_ADCPCLK2_DIV4;  // 16 MHz
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) return HAL_ERROR;

  /**Configure the Systick interrupt time
    */
  if (HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq() / 1000) != 0) return HAL_ERROR;

  /**Configure the Systick
    */
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);

  /* SysTick_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
  return HAL_OK;
}
