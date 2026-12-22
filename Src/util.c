/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Copyright (C) 2020-2021 Emanuel FERU <aerdronix@gmail.com>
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

// Includes
#include <stdio.h>
#include <stdlib.h> // for abs()
#include <string.h>
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "eeprom.h"
#include "util.h"
#include "frame_parser.h"
#include "dma_ring.h"
#include "control_rx.h"
#include "power_output_runtime.h"
#include "arm_session.h"
#include "crc16.h"
#include "BLDC_controller.h"
#include "rtwtypes.h"
#include "comms.h"

#if defined(DEBUG_I2C_LCD) || defined(SUPPORT_LCD)
#include "hd44780.h"
#endif

/* =========================== Variable Definitions =========================== */

//------------------------------------------------------------------------
// Global variables set externally
//------------------------------------------------------------------------
extern volatile adc_buf_t adc_buffer;
extern I2C_HandleTypeDef hi2c2;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart3;

extern int16_t batVoltage;
extern uint8_t backwardDrive;
extern uint8_t buzzerCount;             // global variable for the buzzer counts. can be 1, 2, 3, 4, 5, 6, 7...
extern uint8_t buzzerFreq;              // global variable for the buzzer pitch. can be 1, 2, 3, 4, 5, 6, 7...
extern uint8_t buzzerPattern;           // global variable for the buzzer pattern. can be 1, 2, 3, 4, 5, 6, 7...

extern uint8_t enable;                  // global variable for motor enable
extern volatile int pwml;               // global variable for pwm left
extern volatile int pwmr;               // global variable for pwm right

extern uint8_t nunchuk_data[6];
extern volatile uint32_t timeoutCntGen; // global counter for general timeout counter
extern volatile uint8_t  timeoutFlgGen; // global flag for general timeout counter
extern volatile uint32_t main_loop_counter;

#if defined(CONTROL_PPM_LEFT) || defined(CONTROL_PPM_RIGHT)
extern volatile uint16_t ppm_captured_value[PPM_NUM_CHANNELS+1];
#endif

#if defined(CONTROL_PWM_LEFT) || defined(CONTROL_PWM_RIGHT)
extern volatile uint16_t pwm_captured_ch1_value;
extern volatile uint16_t pwm_captured_ch2_value;
#endif


//------------------------------------------------------------------------
// Global variables set here in util.c
//------------------------------------------------------------------------
// Matlab defines - from auto-code generation
//---------------
RT_MODEL rtM_Left_;                     /* Real-time model */
RT_MODEL rtM_Right_;                    /* Real-time model */
RT_MODEL *const rtM_Left  = &rtM_Left_;
RT_MODEL *const rtM_Right = &rtM_Right_;

extern P rtP_Left;                      /* Block parameters (auto storage) */
DW       rtDW_Left;                     /* Observable states */
ExtU     rtU_Left;                      /* External inputs */
ExtY     rtY_Left;                      /* External outputs */

P        rtP_Right;                     /* Block parameters (auto storage) */
DW       rtDW_Right;                    /* Observable states */
ExtU     rtU_Right;                     /* External inputs */
ExtY     rtY_Right;                     /* External outputs */
//---------------

uint8_t  inIdx      = 0;
uint8_t  inIdx_prev = 0;
#if defined(PRI_INPUT1) && defined(PRI_INPUT2) && defined(AUX_INPUT1) && defined(AUX_INPUT2)
InputStruct input1[INPUTS_NR] = { {0, 0, 0, PRI_INPUT1}, {0, 0, 0, AUX_INPUT1} };
InputStruct input2[INPUTS_NR] = { {0, 0, 0, PRI_INPUT2}, {0, 0, 0, AUX_INPUT2} };
#else
InputStruct input1[INPUTS_NR] = { {0, 0, 0, PRI_INPUT1} };
InputStruct input2[INPUTS_NR] = { {0, 0, 0, PRI_INPUT2} };
#endif

int16_t  speedAvg;                      // average measured speed
int16_t  speedAvgAbs;                   // average measured speed in absolute
uint8_t  timeoutFlgADC    = 0;          // Timeout Flag for ADC Protection:    0 = OK, 1 = Problem detected (line disconnected or wrong ADC data)
uint8_t  timeoutFlgSerial = 0;          // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)
volatile uint32_t lastMainLoopTick     = 0;  // main loop is alive
volatile uint32_t lastValidCommandTick  = 0;  // last validated command received
volatile uint32_t validCommandCounter   = 0;  // incremented for every validated command
volatile uint8_t  controlTimeoutLatched = 0;  // control timeout occurred: neutral required to re-arm
volatile uint8_t  buttonInhibit         = 0;  // power button sequence in progress
ArmIntent         armIntent;                     // logical ARM intent, fences old MOE requests

volatile uint32_t uartErrorCount     = 0;  // UART hardware errors (ORE/FE/NE/PE, DMA)
volatile uint32_t checksumErrorCount = 0;  // frames rejected because of a bad checksum
volatile uint32_t uartDmaOverflowCount = 0; // circular DMA buffer overrun (data lost)
volatile uint32_t uartDmaRestartCount  = 0; // Rx DMA restarts after an error
volatile uint32_t uartOverrunCount     = 0;
volatile uint32_t uartFramingErrorCount = 0;
volatile uint32_t uartNoiseErrorCount  = 0;
volatile uint32_t uartParityErrorCount = 0;
volatile uint32_t uartValidFrameCount  = 0;
volatile uint32_t armAckOverflowCount  = 0;  // ARM status frames dropped because the Tx FIFO was full
volatile uint16_t resetReason          = 0;  // last MCU reset cause (bit mask)
uint16_t          focMaxUs             = 0;  // max FOC interrupt duration in us (1 s window)
uint16_t          focPeakUs            = 0;  // max FOC interrupt duration in us since boot
uint16_t          loopMaxUs            = 0;  // max main loop duration in us (1 s window)
volatile uint32_t loopMaxCycles        = 0;  // max main loop duration in CPU cycles
uint8_t           controlState         = 0;  // arming state machine state

/* Read and clear the MCU reset flags (call once at startup) */
void readResetReason(void) {
  uint16_t reason = 0;
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST))  reason |= RESET_REASON_PIN;
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST))  reason |= RESET_REASON_POWER_ON;
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST))  reason |= RESET_REASON_SOFTWARE;
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST)) reason |= RESET_REASON_IWDG;
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) reason |= RESET_REASON_WWDG;
  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST)) reason |= RESET_REASON_LOW_POWER;
  __HAL_RCC_CLEAR_RESET_FLAGS();
  resetReason = reason;
}

/* Note that a valid command was received (also increments the packet counter) */
void noteValidCommand(void) {
  lastValidCommandTick = HAL_GetTick();
  validCommandCounter++;
}

/* Note a validated control frame together with its command values.
 * Used to confirm a continuous neutral command: any non-neutral frame resets it. */
volatile uint16_t consecutiveNeutralFrames = 0;
volatile uint32_t neutralStartTick         = 0;
/* Global ARM/neutral freshness boundary (see control_rx.c). */
static ControlRx controlPermission;

void noteControlFrame(int16_t cmd1, int16_t cmd2) {
  /* Can be called from the main loop and from capture ISRs: update atomically */
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  noteValidCommand();
  ControlRx_NoteValidFrame(&controlPermission);
  if (ABS(cmd1) < 50 && ABS(cmd2) < 50) {
    if (consecutiveNeutralFrames == 0) neutralStartTick = HAL_GetTick();
    if (consecutiveNeutralFrames < UINT16_MAX) consecutiveNeutralFrames++;
  } else {
    consecutiveNeutralFrames = 0;
  }
  if (!primask) __enable_irq();
}

void resetNeutralConfirmation(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  consecutiveNeutralFrames = 0;
  if (!primask) __enable_irq();
}

uint8_t  ctrlModReqRaw = CTRL_MOD_REQ;
uint8_t  ctrlModReq    = CTRL_MOD_REQ;  // Final control mode request 

#if defined(DEBUG_I2C_LCD) || defined(SUPPORT_LCD)
LCD_PCF8574_HandleTypeDef lcd;
#endif

#ifdef VARIANT_TRANSPOTTER
uint16_t setDistance;                              // target distance in cm
uint16_t VirtAddVarTab[NB_OF_VAR] = {1337};       // Virtual address defined by the user: 0xFFFF value is prohibited
static   uint16_t saveValue       = 0;             // stored in mm
static   uint8_t  saveValue_valid = 0;
#elif !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)
uint16_t VirtAddVarTab[NB_OF_VAR] = {1000, 1001, 1002, 1003, 1004, 1005, 1006, 1007, 1008, 1009,
                                     1010, 1011, 1012, 1013, 1014, 1015, 1016, 1017, 1018};
#else
uint16_t VirtAddVarTab[NB_OF_VAR] = {1000};       // Dummy virtual address to avoid warnings
#endif


//------------------------------------------------------------------------
// Local variables
//------------------------------------------------------------------------
static int16_t INPUT_MAX;             // [-] Input target maximum limitation
static int16_t INPUT_MIN;             // [-] Input target minimum limitation


#if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)
  static uint8_t  cur_spd_valid  = 0;
  static uint8_t  inp_cal_valid  = 0;
#endif

#if defined(CONTROL_ADC)
static uint16_t timeoutCntADC = ADC_PROTECT_TIMEOUT;  // Timeout counter for ADC Protection
#endif

#if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
static uint8_t  rx_buffer_L[SERIAL_BUFFER_SIZE];      // USART Rx DMA circular buffer
static uint32_t rx_buffer_L_len = ARRAY_LEN(rx_buffer_L);
volatile uint8_t usart2_rx_pending = 0;               // set by the USART2 IDLE ISR, processed in the main loop
#if defined(CONTROL_SERIAL_USART2)
static ControlRx usart2_ctrlRx;                      // control RX starts only at the readiness boundary
#endif
#endif
#if defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
static uint16_t timeoutCntSerial_L = SERIAL_TIMEOUT;  // Timeout counter for Rx Serial command
static uint8_t  timeoutFlgSerial_L = 0;               // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)
#endif
#if defined(SIDEBOARD_SERIAL_USART2)
SerialSideboard Sideboard_L;
SerialSideboard Sideboard_L_raw;
static uint32_t Sideboard_L_len = sizeof(Sideboard_L);
#endif

#if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
static uint8_t  rx_buffer_R[SERIAL_BUFFER_SIZE];      // USART Rx DMA circular buffer
static uint32_t rx_buffer_R_len = ARRAY_LEN(rx_buffer_R);
volatile uint8_t usart3_rx_pending = 0;               // set by the USART3 IDLE ISR, processed in the main loop
#if defined(CONTROL_SERIAL_USART3)
static ControlRx usart3_ctrlRx;                      // control RX starts only at the readiness boundary
#endif
#endif
#if defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
static uint16_t timeoutCntSerial_R = SERIAL_TIMEOUT;  // Timeout counter for Rx Serial command
static uint8_t  timeoutFlgSerial_R = 0;               // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)
#endif
#if defined(SIDEBOARD_SERIAL_USART3)
SerialSideboard Sideboard_R;
SerialSideboard Sideboard_R_raw;
static uint32_t Sideboard_R_len = sizeof(Sideboard_R);
#endif

#if defined(CONTROL_SERIAL_USART2)
static SerialCommand commandL;
static SerialCommand commandL_raw;
static uint32_t commandL_len = sizeof(commandL);
  #ifdef CONTROL_IBUS
  static uint16_t ibusL_captured_value[IBUS_NUM_CHANNELS];
  #endif
#endif

#if defined(CONTROL_SERIAL_USART3)
static SerialCommand commandR;
static SerialCommand commandR_raw;
static uint32_t commandR_len = sizeof(commandR);
  #ifdef CONTROL_IBUS
  static uint16_t ibusR_captured_value[IBUS_NUM_CHANNELS];
  #endif
#endif

#if defined(SUPPORT_BUTTONS) || defined(SUPPORT_BUTTONS_LEFT) || defined(SUPPORT_BUTTONS_RIGHT)
static uint8_t button1;                 // Blue
static uint8_t button2;                 // Green
#endif

#ifdef VARIANT_HOVERCAR
static uint8_t brakePressed;
#endif

#if defined(CRUISE_CONTROL_SUPPORT) || (defined(STANDSTILL_HOLD_ENABLE) && (CTRL_TYP_SEL == FOC_CTRL) && (CTRL_MOD_REQ != SPD_MODE))
static uint8_t cruiseCtrlAcv = 0;
static uint8_t standstillAcv = 0;
#endif

/* =========================== Retargeting printf =========================== */
/* retarget the C library printf function to the USART */
#if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  #ifdef __GNUC__
    #define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
  #else
    #define PUTCHAR_PROTOTYPE int fputc(int ch, FILE *f)
  #endif
  PUTCHAR_PROTOTYPE {
    #if defined(DEBUG_SERIAL_USART2)
      HAL_UART_Transmit(&huart2, (uint8_t *)&ch, 1, 1000);
    #elif defined(DEBUG_SERIAL_USART3)
      HAL_UART_Transmit(&huart3, (uint8_t *)&ch, 1, 1000);
    #endif
    return ch;
  }
  
  #ifdef __GNUC__
    int _write(int file, char *data, int len) {
      if (len <= 0) return len;
      /* Send the whole string in one call instead of one blocking call per character */
      #if defined(DEBUG_SERIAL_USART2)
        HAL_UART_Transmit(&huart2, (uint8_t *)data, (uint16_t)len, 1000);
      #elif defined(DEBUG_SERIAL_USART3)
        HAL_UART_Transmit(&huart3, (uint8_t *)data, (uint16_t)len, 1000);
      #endif
      return len;
    }
  #endif
#else
  /* No debug UART: discard printf output. Otherwise the C library falls back
   * to semihosting (BKPT), which hard faults when no debugger is attached. */
  #ifdef __GNUC__
  int _write(int file, char *data, int len) {
    (void)file; (void)data;
    return len;
  }
  #endif
  int fputc(int ch, FILE *f) {
    (void)f;
    return ch;
  }
#endif

 
/* =========================== Initialization Functions =========================== */

void BLDC_Init(void) {
  /* Set BLDC controller parameters */ 
  rtP_Left.b_angleMeasEna       = 0;            // Motor angle input: 0 = estimated angle, 1 = measured angle (e.g. if encoder is available)
  rtP_Left.z_selPhaCurMeasABC   = 0;            // Left motor measured current phases {Green, Blue} = {iA, iB} -> do NOT change
  rtP_Left.z_ctrlTypSel         = CTRL_TYP_SEL;
  rtP_Left.b_diagEna            = DIAG_ENA;
  rtP_Left.i_max                = (I_MOT_MAX * A2BIT_CONV) << 4;        // fixdt(1,16,4)
  rtP_Left.n_max                = N_MOT_MAX << 4;                       // fixdt(1,16,4)
  rtP_Left.b_fieldWeakEna       = FIELD_WEAK_ENA; 
  rtP_Left.id_fieldWeakMax      = (FIELD_WEAK_MAX * A2BIT_CONV) << 4;   // fixdt(1,16,4)
  rtP_Left.a_phaAdvMax          = PHASE_ADV_MAX << 4;                   // fixdt(1,16,4)
  rtP_Left.r_fieldWeakHi        = FIELD_WEAK_HI << 4;                   // fixdt(1,16,4)
  rtP_Left.r_fieldWeakLo        = FIELD_WEAK_LO << 4;                   // fixdt(1,16,4)

  rtP_Right                     = rtP_Left;     // Copy the Left motor parameters to the Right motor parameters
  rtP_Right.z_selPhaCurMeasABC  = 1;            // Right motor measured current phases {Blue, Yellow} = {iB, iC} -> do NOT change

  /* Pack LEFT motor data into RTM */
  rtM_Left->defaultParam        = &rtP_Left;
  rtM_Left->dwork               = &rtDW_Left;
  rtM_Left->inputs              = &rtU_Left;
  rtM_Left->outputs             = &rtY_Left;

  /* Pack RIGHT motor data into RTM */
  rtM_Right->defaultParam       = &rtP_Right;
  rtM_Right->dwork              = &rtDW_Right;
  rtM_Right->inputs             = &rtU_Right;
  rtM_Right->outputs            = &rtY_Right;

  /* Initialize BLDC controllers */
  BLDC_controller_initialize(rtM_Left);
  BLDC_controller_initialize(rtM_Right);
}

void Input_Lim_Init(void) {     // Input Limitations - ! Do NOT touch !
  if (rtP_Left.b_fieldWeakEna || rtP_Right.b_fieldWeakEna) {
    INPUT_MAX = MAX( 1000, FIELD_WEAK_HI);
    INPUT_MIN = MIN(-1000,-FIELD_WEAK_HI);
  } else {
    INPUT_MAX =  1000;
    INPUT_MIN = -1000;
  }
}

#if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)
  /* Read a 16 bit value from the EEPROM. Returns 1 only if the value was found */
  static uint8_t eeReadValue(uint16_t virtAddr, uint16_t *value) {
    *value = 0;
    return (EE_ReadVariable(VirtAddVarTab[virtAddr], value) == 0);
  }
#endif

/* Load the saved configuration. Kept out of Input_Init so the startup code can
 * decide on its own whether the EEPROM result is trustworthy before it enables
 * any command handler. Returns 0 if the EEPROM backend reported an error. */
int configLoad(void) {
  int ok = 1;

  #if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)
    uint16_t writeCheck = 0, readVal = 0;
    uint16_t eeStatus = NO_VALID_PAGE;
    HAL_FLASH_Unlock();
    eeStatus = EE_Init();            /* EEPROM Init */
    if (eeStatus == 0 && eeReadValue(0, &writeCheck) && writeCheck == FLASH_WRITE_KEY) {
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Using the configuration from EEprom\r\n");
      #endif

      if (eeReadValue(1, &readVal)) { rtP_Left.i_max    = rtP_Right.i_max    = (int16_t)readVal; }
      if (eeReadValue(2, &readVal)) { rtP_Left.n_max    = rtP_Right.n_max    = (int16_t)readVal; }
      for (uint8_t i=0; i<INPUTS_NR; i++) {
        uint16_t t1, in1min, in1mid, in1max, t2, in2min, in2mid, in2max;
        uint8_t okFields = eeReadValue( 3+8*i, &t1)     & eeReadValue( 4+8*i, &in1min) & eeReadValue( 5+8*i, &in1mid) & eeReadValue( 6+8*i, &in1max)
                   & eeReadValue( 7+8*i, &t2)     & eeReadValue( 8+8*i, &in2min) & eeReadValue( 9+8*i, &in2mid) & eeReadValue(10+8*i, &in2max);
        /* Accept the stored values only if they are plausible, keep config.h values otherwise */
        if (okFields && t1 <= 3 && t2 <= 3 &&
            (int16_t)in1max > (int16_t)in1min && (int16_t)in2max > (int16_t)in2min) {
          input1[i].typ = (uint8_t)t1;  input1[i].min = (int16_t)in1min;  input1[i].mid = (int16_t)in1mid;  input1[i].max = (int16_t)in1max;
          input2[i].typ = (uint8_t)t2;  input2[i].min = (int16_t)in2min;  input2[i].mid = (int16_t)in2mid;  input2[i].max = (int16_t)in2max;
        } else {
          #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
            printf("Invalid EEprom input limits, using config.h values\r\n");
          #endif
        }
        #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Limits Input1: TYP:%i MIN:%i MID:%i MAX:%i\r\nLimits Input2: TYP:%i MIN:%i MID:%i MAX:%i\r\n",
          input1[i].typ, input1[i].min, input1[i].mid, input1[i].max,
          input2[i].typ, input2[i].min, input2[i].mid, input2[i].max);
        #endif
      }

      /* Reject stored motor limits that would lead to division by zero */
      if (rtP_Left.i_max <= 0) { rtP_Left.i_max = rtP_Right.i_max = (I_MOT_MAX * A2BIT_CONV) << 4; }
      if (rtP_Left.n_max <= 0) { rtP_Left.n_max = rtP_Right.n_max = N_MOT_MAX << 4; }
    } else {
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Using the configuration from config.h\r\n");
      #endif

      for (uint8_t i=0; i<INPUTS_NR; i++) {
        if (input1[i].typDef == 3) {  // If Input type defined is 3 (auto), identify the input type based on the values from config.h
          input1[i].typ = checkInputType(input1[i].min, input1[i].mid, input1[i].max);
        } else {
          input1[i].typ = input1[i].typDef;
        }
        if (input2[i].typDef == 3) {
          input2[i].typ = checkInputType(input2[i].min, input2[i].mid, input2[i].max);
        } else {
          input2[i].typ = input2[i].typDef;
        }
        #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Limits Input1: TYP:%i MIN:%i MID:%i MAX:%i\r\nLimits Input2: TYP:%i MIN:%i MID:%i MAX:%i\r\n",
          input1[i].typ, input1[i].min, input1[i].mid, input1[i].max,
          input2[i].typ, input2[i].min, input2[i].mid, input2[i].max);
        #endif
      }
    }
    HAL_FLASH_Lock();
    if (eeStatus != 0) { ok = 0; }
  #endif

  #ifdef VARIANT_TRANSPOTTER
    enable = 1;

    uint16_t saveValueRead = 0;
    HAL_FLASH_Unlock();
    uint16_t eeStatus = EE_Init();            /* EEPROM Init */
    if (eeStatus == 0 && EE_ReadVariable(VirtAddVarTab[0], &saveValueRead) == 0) {
      saveValue = saveValueRead;
    }
    HAL_FLASH_Lock();

    setDistance = saveValue / 10;   // saveValue is stored in mm, setDistance is handled in cm
    if (setDistance < 20 || setDistance > 260) {
      setDistance = 100;           // default 1.0 m
    }
    if (eeStatus != 0) { ok = 0; }
  #endif

  return ok;
}

void Input_Init(void) {
  #if defined(CONTROL_PPM_LEFT) || defined(CONTROL_PPM_RIGHT)
    PPM_Init();
  #endif

 #if defined(CONTROL_PWM_LEFT) || defined(CONTROL_PWM_RIGHT)
    PWM_Init();
  #endif

  #if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
    UART2_Init();
  #endif
  #if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(FEEDBACK_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
    UART3_Init();
  #endif
  /* Control RX is started later, at the readiness boundary
   * (inputControlRxStart), so commands from the startup phase are never
   * consumed. Debug/sideboard-only UARTs start here. */
  #if defined(CONTROL_SERIAL_USART2)
    ControlRx_Init(&usart2_ctrlRx);
  #elif defined(DEBUG_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
    HAL_UART_Receive_DMA(&huart2, (uint8_t *)rx_buffer_L, sizeof(rx_buffer_L));
    UART_DisableRxErrors(&huart2);
  #endif
  #if defined(CONTROL_SERIAL_USART3)
    ControlRx_Init(&usart3_ctrlRx);
  #elif defined(DEBUG_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
    HAL_UART_Receive_DMA(&huart3, (uint8_t *)rx_buffer_R, sizeof(rx_buffer_R));
    UART_DisableRxErrors(&huart3);
  #endif

  #if defined(DEBUG_I2C_LCD) || defined(SUPPORT_LCD)
    I2C_Init();
    HAL_Delay(50);
    lcd.pcf8574.PCF_I2C_ADDRESS = 0x27;
    lcd.pcf8574.PCF_I2C_TIMEOUT = 5;
    lcd.pcf8574.i2c             = hi2c2;
    lcd.NUMBER_OF_LINES         = NUMBER_OF_LINES_2;
    lcd.type                    = TYPE0;

    if(LCD_Init(&lcd)!=LCD_OK) {
        // error occured
        //TODO while(1);
    }

    LCD_ClearDisplay(&lcd);
    HAL_Delay(5);
    LCD_SetLocation(&lcd, 0, 0);
    #ifdef VARIANT_TRANSPOTTER
      LCD_WriteString(&lcd, "TranspOtter V2.1");
    #else
      LCD_WriteString(&lcd, "Hover V2.0");
    #endif
    LCD_SetLocation(&lcd,  0, 1); LCD_WriteString(&lcd, "Initializing...");
  #endif

  #if defined(VARIANT_TRANSPOTTER) && defined(SUPPORT_LCD)
    LCD_ClearDisplay(&lcd);
    HAL_Delay(5);
    LCD_SetLocation(&lcd,  0, 1); LCD_WriteString(&lcd, "Bat:");
    LCD_SetLocation(&lcd,  8, 1); LCD_WriteString(&lcd, "V");
    LCD_SetLocation(&lcd, 15, 1); LCD_WriteString(&lcd, "A");
    LCD_SetLocation(&lcd,  0, 0); LCD_WriteString(&lcd, "Len:");
    LCD_SetLocation(&lcd,  8, 0); LCD_WriteString(&lcd, "m(");
    LCD_SetLocation(&lcd, 14, 0); LCD_WriteString(&lcd, "m)");
  #endif
}

/**
  * @brief  Disable Rx Errors detection interrupts on UART peripheral (since we do not want DMA to be stopped)
  *         The incorrect data will be filtered based on the START_FRAME and checksum.
  * @param  huart: UART handle.
  * @retval None
  */
#if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2) || \
    defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
void UART_DisableRxErrors(UART_HandleTypeDef *huart)
{  
  CLEAR_BIT(huart->Instance->CR1, USART_CR1_PEIE);    /* Disable PE (Parity Error) interrupts */  
  CLEAR_BIT(huart->Instance->CR3, USART_CR3_EIE);     /* Disable EIE (Frame error, noise error, overrun error) interrupts */
}
#endif


/* =========================== General Functions =========================== */

/* Update both motor commands atomically: the FOC interrupt must not see a new
 * command for one wheel together with the old command of the other wheel. */
void setMotorCommands(int16_t left, int16_t right) {
  __disable_irq();
  pwml = left;
  pwmr = right;
  __enable_irq();
}

void poweronMelody(void) {
    buzzerCount = 0;  // prevent interraction with beep counter
    for (int i = 8; i >= 0; i--) {
      buzzerFreq = (uint8_t)i;
      HAL_Delay(100);
    }
    buzzerFreq = 0;
}

void beepCount(uint8_t cnt, uint8_t freq, uint8_t pattern) {
    buzzerCount   = cnt;
    buzzerFreq    = freq;
    buzzerPattern = pattern;
}

void beepLong(uint8_t freq) {
    buzzerCount = 0;  // prevent interraction with beep counter
    buzzerFreq = freq;
    HAL_Delay(500);
    buzzerFreq = 0;
}

void beepShort(uint8_t freq) {
    buzzerCount = 0;  // prevent interraction with beep counter
    buzzerFreq = freq;
    HAL_Delay(100);
    buzzerFreq = 0;
}

void beepShortMany(uint8_t cnt, int8_t dir) {
    if (dir >= 0) {   // increasing tone
      for(uint8_t i = 2*cnt; i >= 2; i=i-2) {
        beepShort(i + 3);
      }
    } else {          // decreasing tone
      for(uint8_t i = 2; i <= 2*cnt; i=i+2) {
        beepShort(i + 3);
      }
    }
}

void calcAvgSpeed(void) {
    // Calculate measured average speed. The minus sign (-) is because motors spin in opposite directions
    speedAvg = 0;
    #if defined(MOTOR_LEFT_ENA)
      #if defined(INVERT_L_DIRECTION)
        speedAvg -= rtY_Left.n_mot;
      #else
        speedAvg += rtY_Left.n_mot;
      #endif
    #endif
    #if defined(MOTOR_RIGHT_ENA)
      #if defined(INVERT_R_DIRECTION)
        speedAvg += rtY_Right.n_mot;
      #else
        speedAvg -= rtY_Right.n_mot;
      #endif

      // Average only if both motors are enabled
      #if defined(MOTOR_LEFT_ENA)
        speedAvg /= 2;
      #endif  
    #endif

    // Handle the case when SPEED_COEFFICIENT sign is negative (which is when most significant bit is 1)
    if (SPEED_COEFFICIENT & (1 << 16)) {
      speedAvg    = -speedAvg;
    } 
    speedAvgAbs   = abs(speedAvg);
}

 /*
 * Auto-calibration of the ADC Limits
 * This function finds the Minimum, Maximum, and Middle for the ADC input
 * Procedure:
 * - press the power button for more than 5 sec and release after the beep sound
 * - move the potentiometers freely to the min and max limits repeatedly
 * - release potentiometers to the resting postion
 * - press the power button to confirm or wait for the 20 sec timeout
 * The Values will be saved to flash. Values are persistent if you flash with platformio. To erase them, make a full chip erase.
 */
#ifndef DISABLE_BUTTON
void adcCalibLim(void) {
#ifdef AUTO_CALIBRATION_ENA
  calcAvgSpeed();
  if (speedAvgAbs > 5) {    // do not enter this mode if motors are spinning
    return;
  }

#if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)

  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  printf("Input calibration started...\r\n");
  #endif

  readInputRaw();
  // Inititalization: MIN = a high value, MAX = a low value
  int32_t  input1_fixdt = (int32_t)input1[inIdx].raw * 65536;
  int32_t  input2_fixdt = (int32_t)input2[inIdx].raw * 65536;
  int16_t  INPUT1_MIN_temp = MAX_int16_T;
  int16_t  INPUT1_MID_temp = 0;
  int16_t  INPUT1_MAX_temp = MIN_int16_T;
  int16_t  INPUT2_MIN_temp = MAX_int16_T;
  int16_t  INPUT2_MID_temp = 0;
  int16_t  INPUT2_MAX_temp = MIN_int16_T;
  int16_t  input_margin    = 0;
  uint16_t input_cal_timeout = 0;
  
  #ifdef CONTROL_ADC
  if (inIdx == CONTROL_ADC) {
    input_margin = ADC_MARGIN;
  }
  #endif

  // Extract MIN, MAX and MID from ADC while the power button is not pressed
  while (!HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) && input_cal_timeout++ < 4000) {   // 20 sec timeout
    iwdgRefresh();                        // this loop can run up to 20 s
    readInputRaw();
    filtLowPass32(input1[inIdx].raw, FILTER, &input1_fixdt);
    filtLowPass32(input2[inIdx].raw, FILTER, &input2_fixdt);
    
    INPUT1_MID_temp = (int16_t)(input1_fixdt >> 16);// CLAMP(input1_fixdt >> 16, INPUT1_MIN, INPUT1_MAX);   // convert fixed-point to integer
    INPUT2_MID_temp = (int16_t)(input2_fixdt >> 16);// CLAMP(input2_fixdt >> 16, INPUT2_MIN, INPUT2_MAX);
    INPUT1_MIN_temp = MIN(INPUT1_MIN_temp, INPUT1_MID_temp);
    INPUT1_MAX_temp = MAX(INPUT1_MAX_temp, INPUT1_MID_temp);
    INPUT2_MIN_temp = MIN(INPUT2_MIN_temp, INPUT2_MID_temp);
    INPUT2_MAX_temp = MAX(INPUT2_MAX_temp, INPUT2_MID_temp);
    HAL_Delay(5);
  }

  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  printf("Input1 is ");
  #endif
  uint8_t input1TypTemp = checkInputType(INPUT1_MIN_temp, INPUT1_MID_temp, INPUT1_MAX_temp);
  if (input1TypTemp == input1[inIdx].typDef || input1[inIdx].typDef == 3) {  // Accept calibration only if the type is correct OR type was set to 3 (auto)
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("..OK\r\n");
    #endif
  } else {
    input1TypTemp = 0; // Disable input
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("..NOK\r\n");
    #endif
  }

  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  printf("Input2 is ");
  #endif
  uint8_t input2TypTemp = checkInputType(INPUT2_MIN_temp, INPUT2_MID_temp, INPUT2_MAX_temp);
  if (input2TypTemp == input2[inIdx].typDef || input2[inIdx].typDef == 3) {  // Accept calibration only if the type is correct OR type was set to 3 (auto)
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("..OK\r\n");
    #endif
  } else {
    input2TypTemp = 0; // Disable input
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("..NOK\r\n");
    #endif
  }


  // At least one of the inputs is not ignored
  if (input1TypTemp != 0 || input2TypTemp != 0){
    input1[inIdx].typ = input1TypTemp;
    input1[inIdx].min = INPUT1_MIN_temp + input_margin;
    input1[inIdx].mid = INPUT1_MID_temp;
    input1[inIdx].max = INPUT1_MAX_temp - input_margin;

    input2[inIdx].typ = input2TypTemp;
    input2[inIdx].min = INPUT2_MIN_temp + input_margin;
    input2[inIdx].mid = INPUT2_MID_temp;
    input2[inIdx].max = INPUT2_MAX_temp - input_margin;

    inp_cal_valid = 1;    // Mark calibration to be saved in Flash at shutdown
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("Limits Input1: TYP:%i MIN:%i MID:%i MAX:%i\r\nLimits Input2: TYP:%i MIN:%i MID:%i MAX:%i\r\n",
            input1[inIdx].typ, input1[inIdx].min, input1[inIdx].mid, input1[inIdx].max,
            input2[inIdx].typ, input2[inIdx].min, input2[inIdx].mid, input2[inIdx].max);
    #endif
  }else{
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("Both inputs cannot be ignored, calibration rejected.\r\n");
    #endif
  }

#endif
#endif  // AUTO_CALIBRATION_ENA
}
#endif  // DISABLE_BUTTON
 /*
 * Update Maximum Motor Current Limit (via ADC1) and Maximum Speed Limit (via ADC2)
 * Procedure:
 * - press the power button for more than 5 sec and immediatelly after the beep sound press one more time shortly
 * - move and hold the pots to a desired limit position for Current and Speed
 * - press the power button to confirm or wait for the 10 sec timeout
 */
#ifndef DISABLE_BUTTON
void updateCurSpdLim(void) {
  calcAvgSpeed();
  if (speedAvgAbs > 5) {    // do not enter this mode if motors are spinning
    return;
  }

#if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)

  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  printf("Torque and Speed limits update started...\r\n");
  #endif

  int32_t  input1_fixdt = (int32_t)input1[inIdx].raw * 65536;
  int32_t  input2_fixdt = (int32_t)input2[inIdx].raw * 65536;
  uint16_t cur_factor;    // fixdt(0,16,16)
  uint16_t spd_factor;    // fixdt(0,16,16)
  uint16_t cur_spd_timeout = 0;
  cur_spd_valid = 0;

  // Wait for the power button press
  while (!HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) && cur_spd_timeout++ < 2000) {  // 10 sec timeout
    iwdgRefresh();                        // this loop can run up to 10 s
    readInputRaw();
    filtLowPass32(input1[inIdx].raw, FILTER, &input1_fixdt);
    filtLowPass32(input2[inIdx].raw, FILTER, &input2_fixdt);
    HAL_Delay(5);
  }
  // Calculate scaling factors (guard against invalid / equal min-max values)
  int32_t range1 = (int32_t)input1[inIdx].max - input1[inIdx].min;
  int32_t range2 = (int32_t)input2[inIdx].max - input2[inIdx].min;
  int32_t factor1 = (range1 > 0) ? ((input1_fixdt - ((int32_t)input1[inIdx].min * 65536)) / range1) : 0;
  int32_t factor2 = (range2 > 0) ? ((input2_fixdt - ((int32_t)input2[inIdx].min * 65536)) / range2) : 0;
  cur_factor = (uint16_t)CLAMP(factor1, 6553, 65535);    // ADC1, MIN_cur(10%) = 1.5 A
  spd_factor = (uint16_t)CLAMP(factor2, 3276, 65535);    // ADC2, MIN_spd(5%)  = 50 rpm

  if (input1[inIdx].typ != 0){
    // Update current limit
    rtP_Left.i_max = rtP_Right.i_max  = (int16_t)((I_MOT_MAX * A2BIT_CONV * cur_factor) >> 12);    // fixdt(0,16,16) to fixdt(1,16,4)
    cur_spd_valid   = 1;  // Mark update to be saved in Flash at shutdown
  }

  if (input2[inIdx].typ != 0){
    // Update speed limit
    rtP_Left.n_max = rtP_Right.n_max  = (int16_t)((N_MOT_MAX * spd_factor) >> 12);                 // fixdt(0,16,16) to fixdt(1,16,4)
    cur_spd_valid  += 2;  // Mark update to be saved in Flash at shutdown
  }

  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  // cur_spd_valid: 0 = No limit changed, 1 = Current limit changed, 2 = Speed limit changed, 3 = Both limits changed
  printf("Limits (%i)\r\nCurrent: fixdt:%li factor%i i_max:%i \r\nSpeed: fixdt:%li factor:%i n_max:%i\r\n",
          cur_spd_valid, input1_fixdt, cur_factor, rtP_Left.i_max, input2_fixdt, spd_factor, rtP_Left.n_max);
  #endif

#endif
}
#endif  // DISABLE_BUTTON

 /*
 * Standstill Hold Function
 * This function uses Cruise Control to provide an anti-roll functionality at standstill.
 * Only available and makes sense for FOC VOLTAGE or FOC TORQUE mode.
 * 
 * Input:  none
 * Output: standstillAcv
 */
void standstillHold(void) {
  #if defined(STANDSTILL_HOLD_ENABLE) && (CTRL_TYP_SEL == FOC_CTRL) && (CTRL_MOD_REQ != SPD_MODE)
    if (!rtP_Left.b_cruiseCtrlEna) {                                  // If Stanstill in NOT Active -> try Activation
      if (((input1[inIdx].cmd > 50 || input2[inIdx].cmd < -50) && speedAvgAbs < 30) // Check if Brake is pressed AND measured speed is small
          || (input2[inIdx].cmd < 20 && speedAvgAbs < 5)) {           // OR Throttle is small AND measured speed is very small
        rtP_Left.n_cruiseMotTgt   = 0;
        rtP_Right.n_cruiseMotTgt  = 0;
        rtP_Left.b_cruiseCtrlEna  = 1;
        rtP_Right.b_cruiseCtrlEna = 1;
        standstillAcv = 1;
      } 
    }
    else {                                                            // If Stanstill is Active -> try Deactivation
      if (input1[inIdx].cmd < 20 && input2[inIdx].cmd > 50 && !cruiseCtrlAcv) { // Check if Brake is released AND Throttle is pressed AND no Cruise Control
        rtP_Left.b_cruiseCtrlEna  = 0;
        rtP_Right.b_cruiseCtrlEna = 0;
        standstillAcv = 0;
      }
    }
  #endif
}

 /*
 * Electric Brake Function
 * In case of TORQUE mode, this function replaces the motor "freewheel" with a constant braking when the input torque request is 0.
 * This is useful when a small amount of motor braking is desired instead of "freewheel".
 * 
 * Input: speedBlend = fixdt(0,16,15), reverseDir = {0, 1}
 * Output: input2.cmd (Throtle) with brake component included
 */
void electricBrake(uint16_t speedBlend, uint8_t reverseDir) {
  #if defined(ELECTRIC_BRAKE_ENABLE) && (CTRL_TYP_SEL == FOC_CTRL) && (CTRL_MOD_REQ == TRQ_MODE)
    int16_t brakeVal;

    // Make sure the Brake pedal is opposite to the direction of motion AND it goes to 0 as we reach standstill (to avoid Reverse driving) 
    if (speedAvg > 0) {
      brakeVal = (int16_t)((-ELECTRIC_BRAKE_MAX * speedBlend) >> 15);
    } else {
      brakeVal = (int16_t)(( ELECTRIC_BRAKE_MAX * speedBlend) >> 15);
    }

    // Check if direction is reversed
    if (reverseDir) {
      brakeVal = -brakeVal;
    }

    // Calculate the new input2.cmd with brake component included
    if (input2[inIdx].cmd >= 0 && input2[inIdx].cmd < ELECTRIC_BRAKE_THRES) {
      input2[inIdx].cmd = MAX(brakeVal, ((ELECTRIC_BRAKE_THRES - input2[inIdx].cmd) * brakeVal) / ELECTRIC_BRAKE_THRES);
    } else if (input2[inIdx].cmd >= -ELECTRIC_BRAKE_THRES && input2[inIdx].cmd < 0) {
      input2[inIdx].cmd = MIN(brakeVal, ((ELECTRIC_BRAKE_THRES + input2[inIdx].cmd) * brakeVal) / ELECTRIC_BRAKE_THRES);
    } else if (input2[inIdx].cmd >= ELECTRIC_BRAKE_THRES) {
      input2[inIdx].cmd = MAX(brakeVal, ((input2[inIdx].cmd - ELECTRIC_BRAKE_THRES) * INPUT_MAX) / (INPUT_MAX - ELECTRIC_BRAKE_THRES));
    } else {  // when (input2.cmd < -ELECTRIC_BRAKE_THRES)
      input2[inIdx].cmd = MIN(brakeVal, ((input2[inIdx].cmd + ELECTRIC_BRAKE_THRES) * INPUT_MIN) / (INPUT_MIN + ELECTRIC_BRAKE_THRES));
    }
  #endif
}

 /*
 * Cruise Control Function
 * This function activates/deactivates cruise control.
 * 
 * Input: button (as a pulse)
 * Output: cruiseCtrlAcv
 */
void cruiseControl(uint8_t button) {
  #ifdef CRUISE_CONTROL_SUPPORT
    if (button && !rtP_Left.b_cruiseCtrlEna) {                          // Cruise control activated
      rtP_Left.n_cruiseMotTgt   = rtY_Left.n_mot;
      rtP_Right.n_cruiseMotTgt  = rtY_Right.n_mot;
      rtP_Left.b_cruiseCtrlEna  = 1;
      rtP_Right.b_cruiseCtrlEna = 1;
      cruiseCtrlAcv = 1;
      beepShortMany(2, 1);                                              // 200 ms beep delay. Acts as a debounce also.
    } else if (button && rtP_Left.b_cruiseCtrlEna && !standstillAcv) {  // Cruise control deactivated if no Standstill Hold is active
      rtP_Left.b_cruiseCtrlEna  = 0;
      rtP_Right.b_cruiseCtrlEna = 0;
      cruiseCtrlAcv = 0;
      beepShortMany(2, -1);
    }
  #endif
}

 /*
 * Check Input Type
 * This function identifies the input type: 0: Disabled, 1: Normal Pot, 2: Middle Resting Pot
 */
int checkInputType(int16_t min, int16_t mid, int16_t max){

  int type = 0;  
  #ifdef CONTROL_ADC
  int16_t threshold = 400;      // Threshold to define if values are too close
  #else
  int16_t threshold = 200;
  #endif

  if ((min / threshold) == (max / threshold) || (mid / threshold) == (max / threshold) || min > max || mid > max) {
    type = 0;
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    printf("ignored");                // (MIN and MAX) OR (MID and MAX) are close, disable input
    #endif
  } else {
    if ((min / threshold) == (mid / threshold)){
      type = 1;
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
      printf("a normal pot");        // MIN and MID are close, it's a normal pot
      #endif
    } else {
      type = 2;
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
      printf("a mid-resting pot");   // it's a mid resting pot
      #endif
    }

    #ifdef CONTROL_ADC
    if ((min + ADC_MARGIN - ADC_PROTECT_THRESH) > 0 && (max - ADC_MARGIN + ADC_PROTECT_THRESH) < 4095) {
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
      printf(" AND protected");
      #endif
      beepLong(2); // Indicate protection by a beep
    }
    #endif
  }

  return type;
}



/* =========================== Input Functions =========================== */

 /*
 * Calculate Input Command
 * This function realizes dead-band around 0 and scales the input between [out_min, out_max]
 */
void calcInputCmd(InputStruct *in, int16_t out_min, int16_t out_max) {
  switch (in->typ){
    case 1: // Input is a normal pot
      in->cmd = CLAMP(MAP(in->raw, in->min, in->max, 0, out_max), 0, out_max);
      break;
    case 2: // Input is a mid resting pot
      if( in->raw > in->mid - in->dband && in->raw < in->mid + in->dband ) {
        in->cmd = 0;
      } else if(in->raw > in->mid) {
        in->cmd = CLAMP(MAP(in->raw, in->mid + in->dband, in->max, 0, out_max), 0, out_max);
      } else {
        in->cmd = CLAMP(MAP(in->raw, in->mid - in->dband, in->min, 0, out_min), out_min, 0);
      }
      break;
    default: // Input is ignored
      in->cmd = 0;
      break;
  }
}

 /*
 * Function to read the Input Raw values from various input devices
 */
void readInputRaw(void) {
    #ifdef CONTROL_ADC
    if (inIdx == CONTROL_ADC) {
      #ifdef ADC_ALTERNATE_CONNECT
        input1[inIdx].raw = adc_buffer.l_rx2;
        input2[inIdx].raw = adc_buffer.l_tx2;
      #else
        input1[inIdx].raw = adc_buffer.l_tx2;
        input2[inIdx].raw = adc_buffer.l_rx2;
      #endif
    }
    #endif

    #if defined(CONTROL_NUNCHUK) || defined(SUPPORT_NUNCHUK)
    if (Nunchuk_Read() == NUNCHUK_CONNECTED) {
      if (inIdx == CONTROL_NUNCHUK) {
        input1[inIdx].raw = (nunchuk_data[0] - 127) * 8; // X axis 0-255
        input2[inIdx].raw = (nunchuk_data[1] - 128) * 8; // Y axis 0-255
      }
      #ifdef SUPPORT_BUTTONS
        button1 = (uint8_t)nunchuk_data[5] & 1;
        button2 = (uint8_t)(nunchuk_data[5] >> 1) & 1;
      #endif
    }
    #endif

    #if defined(CONTROL_SERIAL_USART2)
    if (inIdx == CONTROL_SERIAL_USART2) {
      #ifdef CONTROL_IBUS
        for (uint8_t i = 0; i < (IBUS_NUM_CHANNELS * 2); i+=2) {
          ibusL_captured_value[(i/2)] = CLAMP(commandL.channels[i] + (commandL.channels[i+1] << 8) - 1000, 0, INPUT_MAX); // 1000-2000 -> 0-1000
        }
        input1[inIdx].raw = (ibusL_captured_value[0] - 500) * 2;
        input2[inIdx].raw = (ibusL_captured_value[1] - 500) * 2; 
      #else
        input1[inIdx].raw = commandL.steer;
        input2[inIdx].raw = commandL.speed;
      #endif
    }
    #endif
    #if defined(CONTROL_SERIAL_USART3)
    if (inIdx == CONTROL_SERIAL_USART3) {
      #ifdef CONTROL_IBUS
        for (uint8_t i = 0; i < (IBUS_NUM_CHANNELS * 2); i+=2) {
          ibusR_captured_value[(i/2)] = CLAMP(commandR.channels[i] + (commandR.channels[i+1] << 8) - 1000, 0, INPUT_MAX); // 1000-2000 -> 0-1000
        }
        input1[inIdx].raw = (ibusR_captured_value[0] - 500) * 2;
        input2[inIdx].raw = (ibusR_captured_value[1] - 500) * 2; 
      #else
        input1[inIdx].raw = commandR.steer;
        input2[inIdx].raw = commandR.speed;
      #endif
    }
    #endif

    #if defined(SIDEBOARD_SERIAL_USART2)
    if (inIdx == SIDEBOARD_SERIAL_USART2) {
      input1[inIdx].raw = Sideboard_L.cmd1;
      input2[inIdx].raw = Sideboard_L.cmd2;
    }
    #endif
    #if defined(SIDEBOARD_SERIAL_USART3)
    if (inIdx == SIDEBOARD_SERIAL_USART3) {
      input1[inIdx].raw = Sideboard_R.cmd1;
      input2[inIdx].raw = Sideboard_R.cmd2;
    }
    #endif

    #if defined(CONTROL_PPM_LEFT) || defined(CONTROL_PPM_RIGHT)
    uint16_t ppm_snapshot[PPM_NUM_CHANNELS + 1];
    PPM_GetSnapshot(ppm_snapshot);          // consistent copy of the ISR captured values
    #endif

    #if defined(CONTROL_PPM_LEFT)
    if (inIdx == CONTROL_PPM_LEFT) {
      input1[inIdx].raw = (ppm_snapshot[0] - 500) * 2;
      input2[inIdx].raw = (ppm_snapshot[1] - 500) * 2;
    }
    #endif
    #if defined(CONTROL_PPM_RIGHT)
    if (inIdx == CONTROL_PPM_RIGHT) {
      input1[inIdx].raw = (ppm_snapshot[0] - 500) * 2;
      input2[inIdx].raw = (ppm_snapshot[1] - 500) * 2;
    }
    #endif
    #if (defined(CONTROL_PPM_LEFT) || defined(CONTROL_PPM_RIGHT)) && defined(SUPPORT_BUTTONS)
      button1 = ppm_snapshot[5] > 500;
      button2 = 0;
    #endif

    #if defined(CONTROL_PWM_LEFT)
    if (inIdx == CONTROL_PWM_LEFT) {
      input1[inIdx].raw = (pwm_captured_ch1_value - 500) * 2;
      input2[inIdx].raw = (pwm_captured_ch2_value - 500) * 2;
    }
    #endif
    #if defined(CONTROL_PWM_RIGHT)
    if (inIdx == CONTROL_PWM_RIGHT) {
      input1[inIdx].raw = (pwm_captured_ch1_value - 500) * 2;
      input2[inIdx].raw = (pwm_captured_ch2_value - 500) * 2;
    }
    #endif

    #ifdef VARIANT_TRANSPOTTER
      #ifdef GAMETRAK_CONNECTION_NORMAL
        input1[inIdx].cmd = adc_buffer.l_rx2;
        input2[inIdx].cmd = adc_buffer.l_tx2;
      #endif
      #ifdef GAMETRAK_CONNECTION_ALTERNATE
        input1[inIdx].cmd = adc_buffer.l_tx2;
        input2[inIdx].cmd = adc_buffer.l_rx2;
      #endif
    #endif
}

 /*
 * Function to handle the ADC, UART and General timeout (Nunchuk, PPM, PWM)
 */
void handleTimeout(void) {
    #ifdef CONTROL_ADC
    if (inIdx == CONTROL_ADC) {
      // If input1 or Input2 is either below MIN - Threshold or above MAX + Threshold, ADC protection timeout
      if (IN_RANGE(input1[inIdx].raw, input1[inIdx].min - ADC_PROTECT_THRESH, input1[inIdx].max + ADC_PROTECT_THRESH) &&
          IN_RANGE(input2[inIdx].raw, input2[inIdx].min - ADC_PROTECT_THRESH, input2[inIdx].max + ADC_PROTECT_THRESH)) {
          timeoutFlgADC = 0;                            // Reset the timeout flag
          timeoutCntADC = 0;                            // Reset the timeout counter
      } else {
        if (timeoutCntADC++ >= ADC_PROTECT_TIMEOUT) {   // Timeout qualification
          timeoutFlgADC = 1;                            // Timeout detected
          timeoutCntADC = ADC_PROTECT_TIMEOUT;          // Limit timout counter value
        }
      }
    }
    #endif

    #if defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
      if (timeoutCntSerial_L++ >= SERIAL_TIMEOUT) {     // Timeout qualification
        timeoutFlgSerial_L = 1;                         // Timeout detected
        timeoutCntSerial_L = SERIAL_TIMEOUT;            // Limit timout counter value
        #if defined(DUAL_INPUTS) && ((defined(CONTROL_SERIAL_USART2) && CONTROL_SERIAL_USART2 == 1) || (defined(SIDEBOARD_SERIAL_USART2) && SIDEBOARD_SERIAL_USART2 == 1))
          inIdx = 0;                                    // Switch to Primary input in case of Timeout on Auxiliary input
        #endif
      } else {                                          // No Timeout
        #if defined(DUAL_INPUTS) && defined(SIDEBOARD_SERIAL_USART2)
          if (Sideboard_L.sensors & SWA_SET) {          // If SWA is set, switch to Sideboard control
            inIdx = SIDEBOARD_SERIAL_USART2;
          } else {
            inIdx = !SIDEBOARD_SERIAL_USART2;
          }
        #elif defined(DUAL_INPUTS) && (defined(CONTROL_SERIAL_USART2) && CONTROL_SERIAL_USART2 == 1)
          inIdx = 1;                                    // Switch to Auxiliary input in case of NO Timeout on Auxiliary input
        #endif
      }
      #if (defined(CONTROL_SERIAL_USART2) && CONTROL_SERIAL_USART2 == 0) || (defined(SIDEBOARD_SERIAL_USART2) && SIDEBOARD_SERIAL_USART2 == 0 && !defined(VARIANT_HOVERBOARD))
        timeoutFlgSerial = timeoutFlgSerial_L;          // Report Timeout only on the Primary Input
      #endif
    #endif

    #if defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
      if (timeoutCntSerial_R++ >= SERIAL_TIMEOUT) {     // Timeout qualification
        timeoutFlgSerial_R = 1;                         // Timeout detected
        timeoutCntSerial_R = SERIAL_TIMEOUT;            // Limit timout counter value
        #if defined(DUAL_INPUTS) && ((defined(CONTROL_SERIAL_USART3) && CONTROL_SERIAL_USART3 == 1) || (defined(SIDEBOARD_SERIAL_USART3) && SIDEBOARD_SERIAL_USART3 == 1))
          inIdx = 0;                                    // Switch to Primary input in case of Timeout on Auxiliary input
        #endif
      } else {                                          // No Timeout
        #if defined(DUAL_INPUTS) && defined(SIDEBOARD_SERIAL_USART3)
          if (Sideboard_R.sensors & SWA_SET) {          // If SWA is set, switch to Sideboard control
            inIdx = SIDEBOARD_SERIAL_USART3;
          } else {
            inIdx = !SIDEBOARD_SERIAL_USART3;
          }
        #elif defined(DUAL_INPUTS) && (defined(CONTROL_SERIAL_USART3) && CONTROL_SERIAL_USART3 == 1)
          inIdx = 1;                                    // Switch to Auxiliary input in case of NO Timeout on Auxiliary input
        #endif
      }
      #if (defined(CONTROL_SERIAL_USART3) && CONTROL_SERIAL_USART3 == 0) || (defined(SIDEBOARD_SERIAL_USART3) && SIDEBOARD_SERIAL_USART3 == 0 && !defined(VARIANT_HOVERBOARD))
        timeoutFlgSerial = timeoutFlgSerial_R;          // Report Timeout only on the Primary Input
      #endif
    #endif

    #if defined(SIDEBOARD_SERIAL_USART2) && defined(SIDEBOARD_SERIAL_USART3)
      timeoutFlgSerial = timeoutFlgSerial_L || timeoutFlgSerial_R;
    #endif

    #if defined(CONTROL_NUNCHUK) || defined(SUPPORT_NUNCHUK) || defined(VARIANT_TRANSPOTTER) || \
        defined(CONTROL_PPM_LEFT) || defined(CONTROL_PPM_RIGHT) || defined(CONTROL_PWM_LEFT) || defined(CONTROL_PWM_RIGHT)
      if (timeoutCntGen++ >= TIMEOUT) {                 // Timeout qualification
        #if defined(CONTROL_NUNCHUK) || defined(SUPPORT_NUNCHUK) || defined(VARIANT_TRANSPOTTER) || \
            (defined(CONTROL_PPM_LEFT) && CONTROL_PPM_LEFT == 0) || (defined(CONTROL_PPM_RIGHT) && CONTROL_PPM_RIGHT == 0) || \
            (defined(CONTROL_PWM_LEFT) && CONTROL_PWM_LEFT == 0) || (defined(CONTROL_PWM_RIGHT) && CONTROL_PWM_RIGHT == 0)
          timeoutFlgGen = 1;                            // Report Timeout only on the Primary Input
          timeoutCntGen = TIMEOUT;
        #endif
        #if defined(DUAL_INPUTS) && ((defined(CONTROL_PPM_LEFT)  && CONTROL_PPM_LEFT == 1) || (defined(CONTROL_PPM_RIGHT) && CONTROL_PPM_RIGHT == 1) || \
                                     (defined(CONTROL_PWM_LEFT)  && CONTROL_PWM_LEFT == 1) || (defined(CONTROL_PWM_RIGHT) && CONTROL_PWM_RIGHT == 1))
          inIdx = 0;                                    // Switch to Primary input in case of Timeout on Auxiliary input
        #endif
      } else {
        #if defined(DUAL_INPUTS) && ((defined(CONTROL_PPM_LEFT)  && CONTROL_PPM_LEFT == 1) || (defined(CONTROL_PPM_RIGHT) && CONTROL_PPM_RIGHT == 1) || \
                                     (defined(CONTROL_PWM_LEFT)  && CONTROL_PWM_LEFT == 1) || (defined(CONTROL_PWM_RIGHT) && CONTROL_PWM_RIGHT == 1))
          inIdx = 1;                                    // Switch to Auxiliary input in case of NO Timeout on Auxiliary input
        #endif
      }
    #endif

    // In case of timeout bring the system to a Safe State
    if (timeoutFlgADC || timeoutFlgSerial || timeoutFlgGen) {
      ctrlModReq  = OPEN_MODE;                                          // Request OPEN_MODE. This will bring the motor power to 0 in a controlled way
      input1[inIdx].cmd  = 0;
      input2[inIdx].cmd  = 0;
    } else {
      ctrlModReq  = ctrlModReqRaw;                                      // Follow the Mode request
    }

    // Beep in case of Input index change
    if (inIdx && !inIdx_prev) {                                         // rising edge
      beepShort(8);
    } else if (!inIdx && inIdx_prev) {                                  // falling edge
      beepShort(18);
    }
}

 /*
 * Function to calculate the command to the motors. This function also manages:
 * - timeout detection
 * - MIN/MAX limitations and deadband
 */
void readCommand(void) {
    readInputRaw();

    #if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)
      calcInputCmd(&input1[inIdx], INPUT_MIN, INPUT_MAX);
      #if !defined(VARIANT_SKATEBOARD)
        calcInputCmd(&input2[inIdx], INPUT_MIN, INPUT_MAX);
      #else
        calcInputCmd(&input2[inIdx], INPUT_BRK, INPUT_MAX);
      #endif
    #endif

    handleTimeout();

    /* Analog inputs are sampled by the main loop itself: refresh the
     * valid-command timestamp when the ADC input is active and valid.
     * Serial/PPM/PWM/Nunchuk update it when a valid frame arrives. */
    uint8_t analogInputActive = 0;
    #ifdef CONTROL_ADC
      if (inIdx == CONTROL_ADC) analogInputActive = 1;
    #endif
    #ifdef VARIANT_TRANSPOTTER
      analogInputActive = 1;            // gametrak is a direct ADC input
    #endif
    if (analogInputActive && !timeoutFlgADC && !timeoutFlgSerial && !timeoutFlgGen) {
      noteControlFrame(input1[inIdx].cmd, input2[inIdx].cmd);
    }

    #ifdef VARIANT_HOVERCAR
    if (inIdx == CONTROL_ADC) {
      brakePressed = (uint8_t)(input1[inIdx].cmd > 50);
    }
    else {
      brakePressed = (uint8_t)(input2[inIdx].cmd < -50);
    }
    #endif

    #if defined(SUPPORT_BUTTONS_LEFT) || defined(SUPPORT_BUTTONS_RIGHT)
      button1 = !HAL_GPIO_ReadPin(BUTTON1_PORT, BUTTON1_PIN);
      button2 = !HAL_GPIO_ReadPin(BUTTON2_PORT, BUTTON2_PIN);
    #endif

    #if defined(CRUISE_CONTROL_SUPPORT) && (defined(SUPPORT_BUTTONS) || defined(SUPPORT_BUTTONS_LEFT) || defined(SUPPORT_BUTTONS_RIGHT))
        cruiseControl(button1);                                           // Cruise control activation/deactivation
    #endif
}


/* =========================== ARM/DISARM Protocol =========================== */

volatile uint8_t armRequested = 0;          // ARM received and not revoked

#if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)

/* Inbound ARM/DISARM command (ROS2 driver -> firmware), 10 bytes */
typedef struct {
  uint16_t start;        // ARM_CMD_FRAME
  uint8_t  version;      // ARM_PROTO_VERSION
  uint8_t  command;      // ARM_CMD_ARM / ARM_CMD_DISARM
  uint16_t session_id;   // driver run identifier
  uint16_t sequence;     // request number inside the session
  uint16_t crc;          // CRC16-CCITT-FALSE over the first 8 bytes
} SerialArmCommand;

/* Outbound ARM/DISARM status (firmware -> ROS2 driver), 14 bytes */
typedef struct {
  uint16_t start;        // ARM_STATUS_FRAME
  uint8_t  version;      // ARM_PROTO_VERSION
  uint8_t  state;        // ARM_STATE_*
  uint8_t  command;      // last processed command
  uint8_t  result;       // ARM_RESULT_*
  uint8_t  reason;       // ARM_REASON_*
  uint8_t  reserved;
  uint16_t session_id;   // echo of the request
  uint16_t sequence;     // echo of the request
  uint16_t crc;          // CRC16-CCITT-FALSE over the first 12 bytes
} SerialArmStatus;

_Static_assert(sizeof(SerialArmCommand) == 10, "SerialArmCommand layout changed");
_Static_assert(sizeof(SerialArmStatus)  == 14, "SerialArmStatus layout changed");

static ArmSession armSession;
static uint8_t  armCmdLast      = 0;

#define ARM_TX_QUEUE_LEN 4
typedef struct {
  SerialArmStatus buf[ARM_TX_QUEUE_LEN];
  uint8_t head;
  uint8_t count;
} ArmTxQueue;

#if defined(FEEDBACK_SERIAL_USART2)
static ArmTxQueue     armTx_L;
static SerialArmStatus armStatusDma_L;
#endif
#if defined(FEEDBACK_SERIAL_USART3)
static ArmTxQueue     armTx_R;
static SerialArmStatus armStatusDma_R;
#endif

static void armTxPush(ArmTxQueue *q, const SerialArmStatus *s) {
  if (q->count < ARM_TX_QUEUE_LEN) {
    q->buf[(q->head + q->count) % ARM_TX_QUEUE_LEN] = *s;
    q->count++;
  } else {
    armAckOverflowCount++;
  }
}

static uint8_t armStateNow(void) {
  /* ARMED only after the MOE owner confirmed the current generation; while it
   * is preparing the answer stays WAIT_NEUTRAL. */
  return power_output_arm_status(enable, armRequested, PowerOutput_Armed());
}

static void sendArmStatus(uint8_t state, uint8_t command, uint8_t result, uint8_t reason,
                          uint16_t session, uint16_t seq) {
  SerialArmStatus s = {0};
  s.start      = (uint16_t)ARM_STATUS_FRAME;
  s.version    = ARM_PROTO_VERSION;
  s.state      = state;
  s.command    = command;
  s.result     = result;
  s.reason     = reason;
  s.session_id = session;
  s.sequence   = seq;
  s.crc        = crc16CcittFalse((const uint8_t *)&s, sizeof(s) - 2);

  /* Queue the frame: it is sent with DMA as soon as the UART is free, so an
   * acknowledgement is not silently lost when a feedback frame is running. */
  #if defined(FEEDBACK_SERIAL_USART2)
    armTxPush(&armTx_L, &s);
  #endif
  #if defined(FEEDBACK_SERIAL_USART3)
    armTxPush(&armTx_R, &s);
  #endif
}

/* Start the pending ARM status transfers (priority over feedback/diagnostics) */
void armStatusService(void) {
  #if defined(FEEDBACK_SERIAL_USART2)
    if (armTx_L.count > 0 && huart2.gState == HAL_UART_STATE_READY) {
      armStatusDma_L = armTx_L.buf[armTx_L.head];
      if (HAL_UART_Transmit_DMA(&huart2, (uint8_t *)&armStatusDma_L, sizeof(armStatusDma_L)) == HAL_OK) {
        armTx_L.head = (uint8_t)((armTx_L.head + 1) % ARM_TX_QUEUE_LEN);
        armTx_L.count--;
      }
    }
  #endif
  #if defined(FEEDBACK_SERIAL_USART3)
    if (armTx_R.count > 0 && huart3.gState == HAL_UART_STATE_READY) {
      armStatusDma_R = armTx_R.buf[armTx_R.head];
      if (HAL_UART_Transmit_DMA(&huart3, (uint8_t *)&armStatusDma_R, sizeof(armStatusDma_R)) == HAL_OK) {
        armTx_R.head = (uint8_t)((armTx_R.head + 1) % ARM_TX_QUEUE_LEN);
        armTx_R.count--;
      }
    }
  #endif
}

/* Send an ARM status frame when the actual arm state changes (e.g. neutral
 * confirmed, emergency timeout, DISARM). */
void sendArmStateIfChanged(void) {
  static uint8_t lastState = 0xFF;
  uint8_t state = armStateNow();
  if (state != lastState) {
    uint8_t reason = ARM_REASON_NONE;
    if (state == ARM_STATE_DISARMED && controlTimeoutLatched) reason = ARM_REASON_EMERGENCY;
    lastState = state;
    sendArmStatus(state, armCmdLast, ARM_RESULT_OK, reason, armSession.activeSession, armSession.lastSequence);
  }
}

static void handleArmCommand(SerialArmCommand *cmd) {
  if (cmd->start != ARM_CMD_FRAME || cmd->version != ARM_PROTO_VERSION) {
    return;
  }
  if (cmd->crc != crc16CcittFalse((const uint8_t *)cmd, sizeof(*cmd) - 2)) {
    return;
  }

  ArmRequest req;
  req.session       = cmd->session_id;
  req.sequence      = cmd->sequence;
  req.command       = cmd->command;
  req.motorFault    = (rtY_Left.z_errCode || rtY_Right.z_errCode) ? 1 : 0;
  req.buttonInhibit = buttonInhibit;
  req.inputValid    = (timeoutFlgADC || timeoutFlgSerial || timeoutFlgGen ||
                       ((HAL_GetTick() - lastValidCommandTick) > CONTROL_TIMEOUT_MS) ||
                       !ControlRx_ArmAllowed(&controlPermission)) ? 0 : 1;
  req.neutral       = (ABS(input1[inIdx].cmd) < 50 && ABS(input2[inIdx].cmd) < 50) ? 1 : 0;

  ArmDecision dec = ArmSession_Handle(&armSession, &req);

  if (dec.disarm) {
    /* Idempotent, also for a stale DISARM: fence the intent, invalidate the
     * permission, then clear both outputs. */
    armRequested = 0;
    enable = 0;
    ArmIntent_New(&armIntent);
    PowerOutput_Revoke();
    armCmdLast = ARM_CMD_DISARM;
  } else if (dec.armGranted) {
    armRequested = 1;
    ArmIntent_New(&armIntent);         // a new logical ARM intent
    armCmdLast   = ARM_CMD_ARM;
    resetNeutralConfirmation();          // renewed neutral confirmation after ARM
  }

  /* Always report the actual state of the controller */
  sendArmStatus(armStateNow(), cmd->command, dec.result, dec.reason,
                cmd->session_id, cmd->sequence);
}

#else
/* No serial control input in this variant: ARM/DISARM is not supported */
void sendArmStateIfChanged(void) { }
void armStatusService(void) { }
#endif


/*
 * USART Rx handling
 * - the DMA transfers the received bytes into a circular buffer
 * - the IDLE interrupt only raises a pending flag
 * - the main loop feeds the new bytes into a streaming frame parser, so
 *   partial frames and several frames per pass are handled correctly
 */
#if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
static DmaRingReader usart2_ring = {0};          // absolute read position in the DMA buffer
static volatile uint32_t usart2_dma_wraps = 0;   // completed DMA buffer turns
volatile uint8_t usart2_rx_error = 0;
  #if defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
  static FrameParser usart2_parser;
  static uint8_t     usart2_parser_ready = 0;
    #if defined(CONTROL_SERIAL_USART2)
    static FrameParser usart2_armParser;
    #endif
  #endif
#endif
#if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
static DmaRingReader usart3_ring = {0};          // absolute read position in the DMA buffer
static volatile uint32_t usart3_dma_wraps = 0;   // completed DMA buffer turns
volatile uint8_t usart3_rx_error = 0;
  #if defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
  static FrameParser usart3_parser;
  static uint8_t     usart3_parser_ready = 0;
    #if defined(CONTROL_SERIAL_USART3)
    static FrameParser usart3_armParser;
    #endif
  #endif
#endif

#if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)
/* Feed received bytes to the control frame parser */
static void usartFeedCommand(FrameParser *parser, FrameParser *armParser, const uint8_t *data, uint32_t len, uint8_t usart_idx) {
  for (uint32_t i = 0; i < len; i++) {
    #if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)
    if (FrameParser_Feed(armParser, data[i])) {
      SerialArmCommand armCmd;
      memcpy(&armCmd, armParser->buf, sizeof(armCmd));
      handleArmCommand(&armCmd);
    }
    #endif
    if (!FrameParser_Feed(parser, data[i])) continue;
    uint8_t accepted = 0;
    while (!accepted) {
      #if defined(CONTROL_SERIAL_USART2)
      if (usart_idx == 2) {
        memcpy(&commandL_raw, parser->buf, commandL_len);
        accepted = usart_process_command(&commandL_raw, &commandL, 2);
      }
      #endif
      #if defined(CONTROL_SERIAL_USART3)
      if (usart_idx == 3) {
        memcpy(&commandR_raw, parser->buf, commandR_len);
        accepted = usart_process_command(&commandR_raw, &commandR, 3);
      }
      #endif
      /* Rejected frame: look for a new frame start inside it */
      if (!accepted && !FrameParser_Reject(parser)) break;
    }
  }
}
#endif

#if defined(SIDEBOARD_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART3)
/* Feed received bytes to the sideboard frame parser */
static void usartFeedSideboard(FrameParser *parser, const uint8_t *data, uint32_t len, uint8_t usart_idx) {
  for (uint32_t i = 0; i < len; i++) {
    if (!FrameParser_Feed(parser, data[i])) continue;
    uint8_t accepted = 0;
    while (!accepted) {
      #if defined(SIDEBOARD_SERIAL_USART2)
      if (usart_idx == 2) {
        memcpy(&Sideboard_L_raw, parser->buf, Sideboard_L_len);
        accepted = usart_process_sideboard(&Sideboard_L_raw, &Sideboard_L, 2);
      }
      #endif
      #if defined(SIDEBOARD_SERIAL_USART3)
      if (usart_idx == 3) {
        memcpy(&Sideboard_R_raw, parser->buf, Sideboard_R_len);
        accepted = usart_process_sideboard(&Sideboard_R_raw, &Sideboard_R, 3);
      }
      #endif
      /* Rejected frame: look for a new frame start inside it */
      if (!accepted && !FrameParser_Reject(parser)) break;
    }
  }
}
#endif

/* (Re)initialize the USART parsers after an error */
#if defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
static void usart2_parserSetup(void) {
  #if defined(CONTROL_SERIAL_USART2)
    #ifdef CONTROL_IBUS
    FrameParser_Init(&usart2_parser, IBUS_LENGTH, IBUS_COMMAND, commandL_len);
    #else
    FrameParser_Init(&usart2_parser, (uint8_t)SERIAL_START_FRAME, (uint8_t)(SERIAL_START_FRAME >> 8), commandL_len);
    #endif
    FrameParser_Init(&usart2_armParser, (uint8_t)ARM_CMD_FRAME, (uint8_t)(ARM_CMD_FRAME >> 8), sizeof(SerialArmCommand));
  #else
    FrameParser_Init(&usart2_parser, (uint8_t)SERIAL_START_FRAME, (uint8_t)(SERIAL_START_FRAME >> 8), Sideboard_L_len);
  #endif
  usart2_parser_ready = 1;
}
#endif

#if defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
static void usart3_parserSetup(void) {
  #if defined(CONTROL_SERIAL_USART3)
    #ifdef CONTROL_IBUS
    FrameParser_Init(&usart3_parser, IBUS_LENGTH, IBUS_COMMAND, commandR_len);
    #else
    FrameParser_Init(&usart3_parser, (uint8_t)SERIAL_START_FRAME, (uint8_t)(SERIAL_START_FRAME >> 8), commandR_len);
    #endif
    FrameParser_Init(&usart3_armParser, (uint8_t)ARM_CMD_FRAME, (uint8_t)(ARM_CMD_FRAME >> 8), sizeof(SerialArmCommand));
  #else
    FrameParser_Init(&usart3_parser, (uint8_t)SERIAL_START_FRAME, (uint8_t)(SERIAL_START_FRAME >> 8), Sideboard_R_len);
  #endif
  usart3_parser_ready = 1;
}
#endif

/* Restart the USART Rx DMA after a UART/DMA error (called from the main loop) */
#if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
void usart2_rx_recover(void) {
  usart2_rx_error = 0;
  uartDmaRestartCount++;
  __HAL_UART_CLEAR_PEFLAG(&huart2);
  (void)HAL_UART_AbortReceive(&huart2);
  usart2_ring.readAbs = 0;
  usart2_dma_wraps    = 0;
  #if defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
  usart2_parserSetup();
  #endif
  int started = (HAL_UART_Receive_DMA(&huart2, (uint8_t *)rx_buffer_L, rx_buffer_L_len) == HAL_OK);
  if (started) {
    UART_DisableRxErrors(&huart2);
  } else {
    usart2_rx_error = 1;                 // retry in the next main loop
  }
  #if defined(CONTROL_SERIAL_USART2)
  if (started) ControlRx_Open(&usart2_ctrlRx); else ControlRx_Close(&usart2_ctrlRx);
  /* A restart is a new boundary: the old ARM/neutral permission is void. */
  inputControlRxRecover(&controlPermission, started);
  resetNeutralConfirmation();
  armRequested = 0;
  #endif
}
#endif

#if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
void usart3_rx_recover(void) {
  usart3_rx_error = 0;
  uartDmaRestartCount++;
  __HAL_UART_CLEAR_PEFLAG(&huart3);
  (void)HAL_UART_AbortReceive(&huart3);
  usart3_ring.readAbs = 0;
  usart3_dma_wraps    = 0;
  #if defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
  usart3_parserSetup();
  #endif
  int started = (HAL_UART_Receive_DMA(&huart3, (uint8_t *)rx_buffer_R, rx_buffer_R_len) == HAL_OK);
  if (started) {
    UART_DisableRxErrors(&huart3);
  } else {
    usart3_rx_error = 1;                 // retry in the next main loop
  }
  #if defined(CONTROL_SERIAL_USART3)
  if (started) ControlRx_Open(&usart3_ctrlRx); else ControlRx_Close(&usart3_ctrlRx);
  /* A restart is a new boundary: the old ARM/neutral permission is void. */
  inputControlRxRecover(&controlPermission, started);
  resetNeutralConfirmation();
  armRequested = 0;
  #endif
}
#endif

/* ---------------------------------------------------------------------------
 * Readiness boundary. ControlRx owns the gate; the hardware actions are
 * injected here so the same boundary function runs in the host test.
 * ------------------------------------------------------------------------- */
#if defined(CONTROL_SERIAL_USART2)
static void usart2BoundaryReset(void *ctx) {
  (void)ctx;
  usart2_rx_pending = 0;
  usart2_rx_error   = 0;
  usart2_ring.readAbs = 0;
  usart2_dma_wraps  = 0;
  __HAL_UART_CLEAR_PEFLAG(&huart2);
  (void)HAL_UART_AbortReceive(&huart2);
  usart2_parserSetup();
  FrameParser_Reset(&usart2_parser);
  FrameParser_Reset(&usart2_armParser);
}
static int usart2BoundaryStart(void *ctx) {
  (void)ctx;
  if (HAL_UART_Receive_DMA(&huart2, (uint8_t *)rx_buffer_L, rx_buffer_L_len) != HAL_OK) {
    usart2_rx_error = 1;
    return 0;
  }
  UART_DisableRxErrors(&huart2);
  return 1;
}
static const ControlRxIo usart2BoundaryIo = { usart2BoundaryReset, usart2BoundaryStart, NULL };
#endif

#if defined(CONTROL_SERIAL_USART3)
static void usart3BoundaryReset(void *ctx) {
  (void)ctx;
  usart3_rx_pending = 0;
  usart3_rx_error   = 0;
  usart3_ring.readAbs = 0;
  usart3_dma_wraps  = 0;
  __HAL_UART_CLEAR_PEFLAG(&huart3);
  (void)HAL_UART_AbortReceive(&huart3);
  usart3_parserSetup();
  FrameParser_Reset(&usart3_parser);
  FrameParser_Reset(&usart3_armParser);
}
static int usart3BoundaryStart(void *ctx) {
  (void)ctx;
  if (HAL_UART_Receive_DMA(&huart3, (uint8_t *)rx_buffer_R, rx_buffer_R_len) != HAL_OK) {
    usart3_rx_error = 1;
    return 0;
  }
  UART_DisableRxErrors(&huart3);
  return 1;
}
static const ControlRxIo usart3BoundaryIo = { usart3BoundaryReset, usart3BoundaryStart, NULL };
#endif

static void permissionBoundaryReset(void *ctx) {
  (void)ctx;
  armRequested = 0;
  controlTimeoutLatched = 0;
  resetNeutralConfirmation();
  neutralStartTick = 0;
  /* lastValidCommandTick intentionally not refreshed: no command is fresh
   * until a real one has been accepted. */
}
static int permissionBoundaryStart(void *ctx) { (void)ctx; return 1; }
static const ControlRxIo permissionBoundaryIo = { NULL, permissionBoundaryStart, permissionBoundaryReset };

/* Start control RX only after the firmware is ready to interpret commands. */
void inputControlRxBegin(void) {
  #if defined(CONTROL_SERIAL_USART2)
    (void)inputControlRxStart(&usart2_ctrlRx, &usart2BoundaryIo, NULL);
  #endif
  #if defined(CONTROL_SERIAL_USART3)
    (void)inputControlRxStart(&usart3_ctrlRx, &usart3BoundaryIo, NULL);
  #endif
  (void)inputControlRxStart(&controlPermission, &permissionBoundaryIo, NULL);
}

/* DMA half/full transfer of the Rx circular buffer: process the data even if
 * no IDLE event occurs. A full transfer also increments the wrap counter used
 * to build the absolute DMA write position. */
static void usartDmaRxEvent(UART_HandleTypeDef *huart, uint8_t fullTransfer) {
  if (huart->Instance == USART2) {
    #if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
    if (fullTransfer) usart2_dma_wraps++;
    usart2_rx_pending = 1;
    #endif
  } else if (huart->Instance == USART3) {
    #if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
    if (fullTransfer) usart3_dma_wraps++;
    usart3_rx_pending = 1;
    #endif
  }
}

void HAL_UART_RxHalfCpltCallback(UART_HandleTypeDef *huart) { usartDmaRxEvent(huart, 0); }
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)      { usartDmaRxEvent(huart, 1); }

/* Called by the HAL on UART errors (ORE/FE/NE/PE, DMA). The HAL may have
 * stopped the Rx DMA: flag it so the main loop can restart it. */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart) {
  uartErrorCount++;
  if (huart->ErrorCode & HAL_UART_ERROR_ORE) uartOverrunCount++;
  if (huart->ErrorCode & HAL_UART_ERROR_FE)  uartFramingErrorCount++;
  if (huart->ErrorCode & HAL_UART_ERROR_NE)  uartNoiseErrorCount++;
  if (huart->ErrorCode & HAL_UART_ERROR_PE)  uartParityErrorCount++;
  if (huart->Instance == USART2) {
    #if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
    usart2_rx_error = 1;
    #endif
  } else if (huart->Instance == USART3) {
    #if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
    usart3_rx_error = 1;
    #endif
  }
}


/*
 * Check for new data received on USART2 with DMA: refactored function from https://github.com/MaJerle/stm32-usart-uart-dma-rx-tx
 * - this function is called from the main loop (pending flag raised by the IDLE interrupt)
 */
void usart2_rx_check(void)
{
  #if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
  #if defined(CONTROL_SERIAL_USART2)
  if (!ControlRx_IsOpen(&usart2_ctrlRx)) return;   /* before the readiness boundary */
  #endif
  /* Consistent snapshot of the absolute DMA write position */
  uint32_t wraps   = usart2_dma_wraps;
  uint32_t counter = __HAL_DMA_GET_COUNTER(huart2.hdmarx);
  if (wraps != usart2_dma_wraps) {                                      // a wrap happened while reading
    counter = __HAL_DMA_GET_COUNTER(huart2.hdmarx);
    wraps   = usart2_dma_wraps;
  }
  uint32_t writeAbs = DmaRing_WritePos(wraps, counter, rx_buffer_L_len);
  uint32_t start    = usart2_ring.readAbs % rx_buffer_L_len;
  uint8_t  overflow;
  uint32_t n = DmaRing_NewData(&usart2_ring, writeAbs, rx_buffer_L_len, &overflow);

  #if defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
  if (!usart2_parser_ready) {
    usart2_parserSetup();
  }
  #endif

  if (overflow) {                                                      // more than a full buffer lost
    uartDmaOverflowCount++;
    resetNeutralConfirmation();                                        // the lost commands are unknown
    #if defined(CONTROL_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART2)
    FrameParser_Reset(&usart2_parser);
    #endif
  }

  if (n > 0) {
    uint32_t first = MIN(n, rx_buffer_L_len - start);                   // bytes until the end of the ring
    #if defined(DEBUG_SERIAL_USART2)
    usart_process_debug(&rx_buffer_L[start], first);
    if (n > first) usart_process_debug(&rx_buffer_L[0], n - first);
    #elif defined(CONTROL_SERIAL_USART2)
    usartFeedCommand(&usart2_parser, &usart2_armParser, &rx_buffer_L[start], first, 2);
    if (n > first) usartFeedCommand(&usart2_parser, &usart2_armParser, &rx_buffer_L[0], n - first, 2);
    #elif defined(SIDEBOARD_SERIAL_USART2)
    usartFeedSideboard(&usart2_parser, &rx_buffer_L[start], first, 2);
    if (n > first) usartFeedSideboard(&usart2_parser, &rx_buffer_L[0], n - first, 2);
    #endif
  }
  #endif
}


/*
 * Check for new data received on USART3 with DMA: refactored function from https://github.com/MaJerle/stm32-usart-uart-dma-rx-tx
 * - this function is called from the main loop (pending flag raised by the IDLE interrupt)
 */
void usart3_rx_check(void)
{
  #if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
  #if defined(CONTROL_SERIAL_USART3)
  if (!ControlRx_IsOpen(&usart3_ctrlRx)) return;   /* before the readiness boundary */
  #endif
  /* Consistent snapshot of the absolute DMA write position */
  uint32_t wraps   = usart3_dma_wraps;
  uint32_t counter = __HAL_DMA_GET_COUNTER(huart3.hdmarx);
  if (wraps != usart3_dma_wraps) {                                      // a wrap happened while reading
    counter = __HAL_DMA_GET_COUNTER(huart3.hdmarx);
    wraps   = usart3_dma_wraps;
  }
  uint32_t writeAbs = DmaRing_WritePos(wraps, counter, rx_buffer_R_len);
  uint32_t start    = usart3_ring.readAbs % rx_buffer_R_len;
  uint8_t  overflow;
  uint32_t n = DmaRing_NewData(&usart3_ring, writeAbs, rx_buffer_R_len, &overflow);

  #if defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
  if (!usart3_parser_ready) {
    usart3_parserSetup();
  }
  #endif

  if (overflow) {                                                      // more than a full buffer lost
    uartDmaOverflowCount++;
    resetNeutralConfirmation();                                        // the lost commands are unknown
    #if defined(CONTROL_SERIAL_USART3) || defined(SIDEBOARD_SERIAL_USART3)
    FrameParser_Reset(&usart3_parser);
    #endif
  }

  if (n > 0) {
    uint32_t first = MIN(n, rx_buffer_R_len - start);                   // bytes until the end of the ring
    #if defined(DEBUG_SERIAL_USART3)
    usart_process_debug(&rx_buffer_R[start], first);
    if (n > first) usart_process_debug(&rx_buffer_R[0], n - first);
    #elif defined(CONTROL_SERIAL_USART3)
    usartFeedCommand(&usart3_parser, &usart3_armParser, &rx_buffer_R[start], first, 3);
    if (n > first) usartFeedCommand(&usart3_parser, &usart3_armParser, &rx_buffer_R[0], n - first, 3);
    #elif defined(SIDEBOARD_SERIAL_USART3)
    usartFeedSideboard(&usart3_parser, &rx_buffer_R[start], first, 3);
    if (n > first) usartFeedSideboard(&usart3_parser, &rx_buffer_R[0], n - first, 3);
    #endif
  }
  #endif
}

/*
 * Process Rx debug user command input
 */
#if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
void usart_process_debug(uint8_t *userCommand, uint32_t len)
{
  #ifdef DEBUG_SERIAL_PROTOCOL
    static uint8_t debug_buffer[SERIAL_BUFFER_SIZE];
    static size_t pos = 0;
    static enum {
      WAIT_START,
      IN_FRAME
    } state = WAIT_START;

    for (size_t i = 0; i < len; i++) {
      if (state == WAIT_START) {
        pos = 0;
      }
      if (userCommand[i] == '$') {
        state = IN_FRAME;
      }
      if (state != IN_FRAME) {
        continue;
      }

      debug_buffer[pos++] = userCommand[i];
      if (userCommand[i] == '\n' || userCommand[i] == '\r') {
        state = WAIT_START;
        handle_input(debug_buffer, pos);
        continue;
      }
      
      if (pos >= SERIAL_BUFFER_SIZE) {
        state = WAIT_START;
        pos = 0;
      }
    }
  #endif
}

#endif // SERIAL_DEBUG

/*
 * Process command Rx data
 * - if the command_in data is valid (correct START_FRAME and checksum) copy the command_in to command_out
 */
#if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)
uint8_t usart_process_command(SerialCommand *command_in, SerialCommand *command_out, uint8_t usart_idx)
{
  #ifdef CONTROL_IBUS
    uint16_t ibus_chksum;
    if (command_in->start == IBUS_LENGTH && command_in->type == IBUS_COMMAND) {
      ibus_chksum = 0xFFFF - IBUS_LENGTH - IBUS_COMMAND;
      for (uint8_t i = 0; i < (IBUS_NUM_CHANNELS * 2); i++) {
        ibus_chksum -= command_in->channels[i];
      }
      if (ibus_chksum == (uint16_t)((command_in->checksumh << 8) + command_in->checksuml)) {
        *command_out = *command_in;
        {
          int16_t ibus1 = (int16_t)(((uint16_t)command_in->channels[0] | ((uint16_t)command_in->channels[1] << 8)) - 1500) * 2;
          int16_t ibus2 = (int16_t)(((uint16_t)command_in->channels[2] | ((uint16_t)command_in->channels[3] << 8)) - 1500) * 2;
          noteControlFrame(ibus1, ibus2);
        }
        if (usart_idx == 2) {             // Sideboard USART2
          #ifdef CONTROL_SERIAL_USART2
          timeoutFlgSerial_L = 0;         // Clear timeout flag
          timeoutCntSerial_L = 0;         // Reset timeout counter
          #endif
        } else if (usart_idx == 3) {      // Sideboard USART3
          #ifdef CONTROL_SERIAL_USART3
          timeoutFlgSerial_R = 0;         // Clear timeout flag
          timeoutCntSerial_R = 0;         // Reset timeout counter
          #endif
        }
        uartValidFrameCount++;
        return 1;
      } else {
        checksumErrorCount++;
      }
    }
  #else
  uint16_t checksum;
  if (command_in->start == SERIAL_START_FRAME) {
    checksum = (uint16_t)(command_in->start ^ command_in->steer ^ command_in->speed);
    if (command_in->checksum == checksum) {
      *command_out = *command_in;
      noteControlFrame(command_in->steer, command_in->speed);
      if (usart_idx == 2) {             // Sideboard USART2
        #ifdef CONTROL_SERIAL_USART2
        timeoutFlgSerial_L = 0;         // Clear timeout flag
        timeoutCntSerial_L = 0;         // Reset timeout counter
        #endif
      } else if (usart_idx == 3) {      // Sideboard USART3
        #ifdef CONTROL_SERIAL_USART3
        timeoutFlgSerial_R = 0;         // Clear timeout flag
        timeoutCntSerial_R = 0;         // Reset timeout counter
        #endif
      }
      uartValidFrameCount++;
      return 1;
    } else {
      checksumErrorCount++;
    }
  }
  #endif
  return 0;
}
#endif

/*
 * Process Sideboard Rx data
 * - if the Sideboard_in data is valid (correct START_FRAME and checksum) copy the Sideboard_in to Sideboard_out
 */
#if defined(SIDEBOARD_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART3)
uint8_t usart_process_sideboard(SerialSideboard *Sideboard_in, SerialSideboard *Sideboard_out, uint8_t usart_idx)
{
  uint16_t checksum;
  if (Sideboard_in->start == SERIAL_START_FRAME) {
    checksum = (uint16_t)(Sideboard_in->start ^ Sideboard_in->pitch ^ Sideboard_in->dPitch ^ Sideboard_in->cmd1 ^ Sideboard_in->cmd2 ^ Sideboard_in->sensors);
    if (Sideboard_in->checksum == checksum) {
      *Sideboard_out = *Sideboard_in;
      noteControlFrame(Sideboard_in->cmd1, Sideboard_in->cmd2);
      if (usart_idx == 2) {             // Sideboard USART2
        #ifdef SIDEBOARD_SERIAL_USART2
        timeoutCntSerial_L  = 0;        // Reset timeout counter
        timeoutFlgSerial_L = 0;         // Clear timeout flag
        #endif
      } else if (usart_idx == 3) {      // Sideboard USART3
        #ifdef SIDEBOARD_SERIAL_USART3
        timeoutCntSerial_R = 0;         // Reset timeout counter
        timeoutFlgSerial_R = 0;         // Clear timeout flag
        #endif
      }
      uartValidFrameCount++;
      return 1;
    } else {
      checksumErrorCount++;
    }
  }
  return 0;
}
#endif


/* =========================== Sideboard Functions =========================== */

/*
 * Sideboard LEDs Handling
 * This function manages the leds behavior connected to the sideboard
 */
void sideboardLeds(uint8_t *leds) {
  #if defined(SIDEBOARD_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART3)
    // Enable flag: use LED4 (bottom Blue)
    // enable == 1, turn on led
    // enable == 0, blink led
    if (enable) {
      *leds |= LED4_SET;
    } else if (!enable && (main_loop_counter % 20 == 0)) {
      *leds ^= LED4_SET;
    }

    // Backward Drive: use LED5 (upper Blue)
    // backwardDrive == 1, blink led
    // backwardDrive == 0, turn off led
    if (backwardDrive && (main_loop_counter % 50 == 0)) {
      *leds ^= LED5_SET;
    }

    // Brake: use LED5 (upper Blue)
    // brakePressed == 1, turn on led
    // brakePressed == 0, turn off led
    #ifdef VARIANT_HOVERCAR
      if (brakePressed) {
        *leds |= LED5_SET;
      } else if (!brakePressed && !backwardDrive) {
        *leds &= ~LED5_SET;
      }
    #endif

    // Battery Level Indicator: use LED1, LED2, LED3
    if (main_loop_counter % BAT_BLINK_INTERVAL == 0) {              //  | RED (LED1) | YELLOW (LED3) | GREEN (LED2) |
      if (batVoltage < BAT_DEAD) {                                  //  |     0      |       0       |      0       |
        *leds &= ~LED1_SET & ~LED3_SET & ~LED2_SET;
      } else if (batVoltage < BAT_LVL1) {                           //  |     B      |       0       |      0       |
        *leds ^= LED1_SET;
        *leds &= ~LED3_SET & ~LED2_SET;
      } else if (batVoltage < BAT_LVL2) {                           //  |     1      |       0       |      0       |
        *leds |= LED1_SET;
        *leds &= ~LED3_SET & ~LED2_SET;
      } else if (batVoltage < BAT_LVL3) {                           //  |     0      |       B       |      0       |
        *leds ^= LED3_SET;
        *leds &= ~LED1_SET & ~LED2_SET;
      } else if (batVoltage < BAT_LVL4) {                           //  |     0      |       1       |      0       |
        *leds |= LED3_SET;
        *leds &= ~LED1_SET & ~LED2_SET;
      } else if (batVoltage < BAT_LVL5) {                           //  |     0      |       0       |      B       |
        *leds ^= LED2_SET;
        *leds &= ~LED1_SET & ~LED3_SET;
      } else {                                                      //  |     0      |       0       |      1       |
        *leds |= LED2_SET;
        *leds &= ~LED1_SET & ~LED3_SET;
      }
    }

    // Error handling
    // Critical error:  LED1 on (RED)     + high pitch beep (hadled in main)
    // Soft error:      LED3 on (YELLOW)  + low  pitch beep (hadled in main)
    if (rtY_Left.z_errCode || rtY_Right.z_errCode) {
      *leds |= LED1_SET;
      *leds &= ~LED3_SET & ~LED2_SET;
    }
    if (timeoutFlgADC || timeoutFlgSerial) {
      *leds |= LED3_SET;
      *leds &= ~LED1_SET & ~LED2_SET;
    }
  #endif
}

/*
 * Sideboard Sensor Handling
 * This function manages the sideboards photo sensors.
 * In non-hoverboard variants, the sensors are used as push buttons.
 */
void sideboardSensors(uint8_t sensors) {
  #if !defined(VARIANT_HOVERBOARD) && (defined(SIDEBOARD_SERIAL_USART2) || defined(SIDEBOARD_SERIAL_USART3))
    static uint8_t sensor1_index;                                 // holds the press index number for sensor1, when used as a button
    static uint8_t sensor1_prev,  sensor2_prev;
    uint8_t sensor1_trig = 0, sensor2_trig = 0;
    #if defined(SIDEBOARD_SERIAL_USART2)
    uint8_t  sideboardIdx = SIDEBOARD_SERIAL_USART2;
    uint16_t sideboardSns = Sideboard_L.sensors;
    #else
    uint8_t  sideboardIdx = SIDEBOARD_SERIAL_USART3;
    uint16_t sideboardSns = Sideboard_R.sensors;
    #endif

    if (inIdx == sideboardIdx) {                                  // Use Sideboard data
      sensor1_index = 2 + ((sideboardSns & SWB_SET) >> 9);        // SWB on RC transmitter is used to change Control Type
      if (sensor1_index == 2) {                                   // FOC control Type
        sensor1_index = (sideboardSns & SWC_SET) >> 11;           // SWC on RC transmitter is used to change Control Mode
      }
      sensor1_trig  = sensor1_index != sensor1_prev;              // rising or falling edge change detection
      if (inIdx != inIdx_prev) {                                  // Force one update at Input idx change
        sensor1_trig  = 1;
      }
      sensor1_prev  = sensor1_index;
    } else {                                                      // Use Optical switches
      sensor1_trig  = (sensors & SENSOR1_SET) && !sensor1_prev;   // rising edge detection
      sensor1_prev  =  sensors & SENSOR1_SET;
    }

    // Control MODE and Control Type Handling
    if (sensor1_trig) {
      switch (sensor1_index) {
        case 0:     // FOC VOLTAGE
          rtP_Left.z_ctrlTypSel = rtP_Right.z_ctrlTypSel = FOC_CTRL;
          ctrlModReqRaw         = VLT_MODE;
          break;
        case 1:     // FOC SPEED
          rtP_Left.z_ctrlTypSel = rtP_Right.z_ctrlTypSel = FOC_CTRL;
          ctrlModReqRaw         = SPD_MODE;
          break;
        case 2:     // FOC TORQUE
          rtP_Left.z_ctrlTypSel = rtP_Right.z_ctrlTypSel = FOC_CTRL;
          ctrlModReqRaw         = TRQ_MODE;
          break;
        case 3:     // SINUSOIDAL
          rtP_Left.z_ctrlTypSel = rtP_Right.z_ctrlTypSel = SIN_CTRL;
          break;
        case 4:     // COMMUTATION
          rtP_Left.z_ctrlTypSel = rtP_Right.z_ctrlTypSel = COM_CTRL;
          break;
      }
      if (inIdx == inIdx_prev) { beepShortMany(sensor1_index + 1, 1); }
      if (++sensor1_index > 4) { sensor1_index = 0; }
    }

                                                             // Field Weakening Activation/Deactivation
      static uint8_t  sensor2_index = 1;                          // holds the press index number for sensor2, when used as a button

      // Override in case the Sideboard control is Active
      if (inIdx == sideboardIdx) {                                // Use Sideboard data
        sensor2_index = (sideboardSns & SWD_SET) >> 13;           // SWD on RC transmitter is used to Activate/Deactivate Field Weakening
        sensor2_trig  = sensor2_index != sensor2_prev;            // rising or falling edge change detection
        if (inIdx != inIdx_prev) {                                // Force one update at Input idx change
          sensor2_trig  = 1;
        }
        sensor2_prev  = sensor2_index;
      }else{
        sensor2_trig  = (sensors & SENSOR2_SET) && !sensor2_prev;   // rising edge detection
        sensor2_prev  =  sensors & SENSOR2_SET;
      }

      #ifdef CRUISE_CONTROL_SUPPORT                                 // Cruise Control Activation/Deactivation
        if (sensor2_trig) {
          cruiseControl(sensor2_trig);
        }
      #else
        if (sensor2_trig) {
          switch (sensor2_index) {
            case 0:     // FW Disabled
              rtP_Left.b_fieldWeakEna  = 0; 
              rtP_Right.b_fieldWeakEna = 0;
              Input_Lim_Init();
              break;
            case 1:     // FW Enabled
              rtP_Left.b_fieldWeakEna  = 1; 
              rtP_Right.b_fieldWeakEna = 1;
              Input_Lim_Init();
              break; 
          }
          if (inIdx == inIdx_prev) { beepShortMany(sensor2_index + 1, 1); }
          if (++sensor2_index > 1) { sensor2_index = 0; }
        }
      #endif  // CRUISE_CONTROL_SUPPORT
  #endif
}



/* =========================== Poweroff Functions =========================== */

 /*
 * Save Configuration to Flash
 * This function makes sure data is not lost after power-off
 */
void saveConfig() {
  #ifdef VARIANT_TRANSPOTTER
    if (saveValue_valid) {
      HAL_FLASH_Unlock();
      if (EE_WriteVariable(VirtAddVarTab[0], saveValue) != HAL_OK) {
        #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
          printf("EEPROM write failed\r\n");
        #endif
      }
      HAL_FLASH_Lock();
    }
  #endif
  #if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)
    if (inp_cal_valid || cur_spd_valid) {
      #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
        printf("Saving configuration to EEprom\r\n");
      #endif

      uint8_t eeOk = 1;
      HAL_FLASH_Unlock();
      eeOk &= (EE_WriteVariable(VirtAddVarTab[0] , (uint16_t)FLASH_WRITE_KEY) == HAL_OK);
      eeOk &= (EE_WriteVariable(VirtAddVarTab[1] , (uint16_t)rtP_Left.i_max)   == HAL_OK);
      eeOk &= (EE_WriteVariable(VirtAddVarTab[2] , (uint16_t)rtP_Left.n_max)   == HAL_OK);
      for (uint8_t i=0; i<INPUTS_NR; i++) {
        eeOk &= (EE_WriteVariable(VirtAddVarTab[ 3+8*i] , (uint16_t)input1[i].typ) == HAL_OK);
        eeOk &= (EE_WriteVariable(VirtAddVarTab[ 4+8*i] , (uint16_t)input1[i].min) == HAL_OK);
        eeOk &= (EE_WriteVariable(VirtAddVarTab[ 5+8*i] , (uint16_t)input1[i].mid) == HAL_OK);
        eeOk &= (EE_WriteVariable(VirtAddVarTab[ 6+8*i] , (uint16_t)input1[i].max) == HAL_OK);
        eeOk &= (EE_WriteVariable(VirtAddVarTab[ 7+8*i] , (uint16_t)input2[i].typ) == HAL_OK);
        eeOk &= (EE_WriteVariable(VirtAddVarTab[ 8+8*i] , (uint16_t)input2[i].min) == HAL_OK);
        eeOk &= (EE_WriteVariable(VirtAddVarTab[ 9+8*i] , (uint16_t)input2[i].mid) == HAL_OK);
        eeOk &= (EE_WriteVariable(VirtAddVarTab[10+8*i] , (uint16_t)input2[i].max) == HAL_OK);
      }
      HAL_FLASH_Lock();
      if (!eeOk) {
        #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
          printf("EEPROM write failed\r\n");
        #endif
      }
    }
  #endif 
}


void poweroff(uint8_t reason) {
  enable = 0;
  /* Invalidate the permission, then force the power stage off immediately
   * instead of waiting for the next FOC interrupt. */
  PowerOutput_Revoke();
  /* Save the configuration first: the melody and the status frame take time
   * and the supply can be cut right after the power latch is released. */
  saveConfig();
  sendPoweroffStatus(reason);
  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
  printf("-- Motors disabled --\r\n");
  #endif
  buzzerCount = 0;  // prevent interraction with beep counter
  buzzerPattern = 0;
  for (int i = 0; i < 8; i++) {
    buzzerFreq = (uint8_t)i;
    iwdgRefresh();
    HAL_Delay(100);
  }
  #ifndef DISABLE_BUTTON
  HAL_GPIO_WritePin(OFF_PORT, OFF_PIN, GPIO_PIN_RESET);
  #else
  buzzerFreq = 0;   // no power latch to cut the supply: stop the buzzer before waiting
  #endif
  /* Terminal state: keep the watchdog alive, a reset would restart the board */
  while(1) {
    iwdgRefresh();
    HAL_Delay(100);
  }
}


void poweroffPressCheck(void) {
  #ifndef DISABLE_BUTTON
  #if !defined(VARIANT_HOVERBOARD) && !defined(VARIANT_TRANSPOTTER)
    /* Non-blocking power button state machine.
     * The motors are disabled as soon as a press is confirmed, not on release. */
    enum { BTN_IDLE = 0, BTN_DEBOUNCE, BTN_PRESSED, BTN_WAIT_SECOND, BTN_SECOND_PRESSED };
    static uint8_t  btnState  = BTN_IDLE;
    static uint32_t btnTick   = 0;
    static uint8_t  btnBeeped = 0;
    uint8_t  pressed = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) != 0);
    uint32_t now     = HAL_GetTick();

    switch (btnState) {
      case BTN_IDLE:
        if (pressed) { btnTick = now; btnState = BTN_DEBOUNCE; }
        break;
      case BTN_DEBOUNCE:                        // 30 ms debounce
        if (!pressed) {
          btnState = BTN_IDLE;
        } else if (now - btnTick >= 30) {
          enable    = 0;                       // disable the motors IMMEDIATELY
          buttonInhibit = 1;                   // block re-arming until the sequence ends
          btnTick   = now;
          btnBeeped = 0;
          btnState  = BTN_PRESSED;
        }
        break;
      case BTN_PRESSED:
        if (pressed) {
          if (!btnBeeped && now - btnTick >= 5000) { beepShort(5); btnBeeped = 1; }
        } else {
          uint32_t duration = now - btnTick;
          if (duration >= 5000) {               // long press: wait for an optional 2nd press
            btnTick  = now;
            btnState = BTN_WAIT_SECOND;
          } else if (duration > 80) {           // short press: power off
            #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
              printf("Powering off, button has been pressed\r\n");
            #endif
            poweroff(POWEROFF_REASON_BUTTON);
          } else {
            btnState = BTN_IDLE;
            buttonInhibit = 0;
          }
        }
        break;
      case BTN_WAIT_SECOND:                     // 1 s window for the 2nd press
        if (pressed) {
          btnState = BTN_SECOND_PRESSED;
        } else if (now - btnTick >= 1000) {     // long press only: calibrate ADC limits
          #ifdef AUTO_CALIBRATION_ENA
          beepLong(16);
          adcCalibLim();
          beepShort(5);
          #endif
          btnState = BTN_IDLE;
          buttonInhibit = 0;
        }
        break;
      case BTN_SECOND_PRESSED:                  // 2nd press: adjust current/speed limits
        if (!pressed) {
          beepLong(8);
          updateCurSpdLim();
          beepShort(5);
          btnState = BTN_IDLE;
          buttonInhibit = 0;
        }
        break;
    }
  #elif defined(VARIANT_TRANSPOTTER)
    enum { TP_IDLE = 0, TP_PRESSED, TP_WAIT_SECOND, TP_SECOND_PRESSED, TP_CONFIRM };
    static uint8_t  tpState = TP_IDLE;
    static uint32_t tpTick  = 0;
    uint8_t  pressed = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) != 0);
    uint32_t now     = HAL_GetTick();

    switch (tpState) {
      case TP_IDLE:
        if (pressed) { enable = 0; buttonInhibit = 1; tpState = TP_PRESSED; }
        break;
      case TP_PRESSED:
        if (!pressed) { beepShort(5); tpTick = now; tpState = TP_WAIT_SECOND; }
        break;
      case TP_WAIT_SECOND:                     // 300 ms window for the 2nd press
        if (pressed) {
          tpState = TP_SECOND_PRESSED;
        } else if (now - tpTick >= 300) {
          setDistance += 25;                   // 0.25 m step
          if (setDistance > 260) {
            setDistance = 50;
          }
          beepShort(setDistance / 25);
          saveValue = setDistance * 10;        // store in mm
          saveValue_valid = 1;
          tpState = TP_IDLE;
          buttonInhibit = 0;
        }
        break;
      case TP_SECOND_PRESSED:
        if (!pressed) { beepLong(5); tpTick = now; tpState = TP_CONFIRM; }
        break;
      case TP_CONFIRM:
        if (now - tpTick >= 350) { poweroff(POWEROFF_REASON_BUTTON); }
        break;
    }
  #else
    static uint8_t btnLatched = 0;
    uint8_t pressed = (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN) != 0);
    if (!btnLatched) {
      if (pressed) { enable = 0; buttonInhibit = 1; btnLatched = 1; }   // disable motors immediately
    } else if (!pressed) {
      poweroff(POWEROFF_REASON_BUTTON);                 // release power-latch
    }
  #endif
  #endif  // DISABLE_BUTTON
}



/* =========================== Filtering Functions =========================== */

  /* Low pass filter fixed-point 32 bits: fixdt(1,32,16)
  * Max:  32767.99998474121
  * Min: -32768
  * Res:  1.52587890625e-05
  * 
  * Inputs:       u     = int16 or int32
  * Outputs:      y     = fixdt(1,32,16)
  * Parameters:   coef  = fixdt(0,16,16) = [0,65535U]
  * 
  * Example: 
  * If coef = 0.8 (in floating point), then coef = 0.8 * 2^16 = 52429 (in fixed-point)
  * filtLowPass16(u, 52429, &y);
  * yint = (int16_t)(y >> 16); // the integer output is the fixed-point ouput shifted by 16 bits
  */
void filtLowPass32(int32_t u, uint16_t coef, int32_t *y) {
  int64_t tmp;  
  tmp = ((int64_t)((u << 4) - (*y >> 12)) * coef) >> 4;
  tmp = CLAMP(tmp, -2147483648LL, 2147483647LL);  // Overflow protection: 2147483647LL = 2^31 - 1
  *y = (int32_t)tmp + (*y);
}
  // Old filter
  // Inputs:       u     = int16
  // Outputs:      y     = fixdt(1,32,20)
  // Parameters:   coef  = fixdt(0,16,16) = [0,65535U]
  // yint = (int16_t)(y >> 20); // the integer output is the fixed-point ouput shifted by 20 bits
  // void filtLowPass32(int16_t u, uint16_t coef, int32_t *y) {
  //   int32_t tmp;  
  //   tmp = (int16_t)(u << 4) - (*y >> 16);  
  //   tmp = CLAMP(tmp, -32768, 32767);  // Overflow protection  
  //   *y  = coef * tmp + (*y);
  // }


  /* rateLimiter16(int16_t u, int16_t rate, int16_t *y);
  * Inputs:       u     = int16
  * Outputs:      y     = fixdt(1,16,4)
  * Parameters:   rate  = fixdt(1,16,4) = [0, 32767] Do NOT make rate negative (>32767)
  */
void rateLimiter16(int16_t u, int16_t rate, int16_t *y) {
  int16_t q0;
  int16_t q1;

  q0 = (u << 4)  - *y;

  if (q0 > rate) {
    q0 = rate;
  } else {
    q1 = -rate;
    if (q0 < q1) {
      q0 = q1;
    }
  }

  *y = q0 + *y;
}


  /* mixerFcn(rtu_speed, rtu_steer, &rty_speedR, &rty_speedL); 
  * Inputs:       rtu_speed, rtu_steer                  = fixdt(1,16,4)
  * Outputs:      rty_speedR, rty_speedL                = int16_t
  * Parameters:   SPEED_COEFFICIENT, STEER_COEFFICIENT  = fixdt(0,16,14)
  */
void mixerFcn(int16_t rtu_speed, int16_t rtu_steer, int16_t *rty_speedR, int16_t *rty_speedL) {
    int16_t prodSpeed;
    int16_t prodSteer;
    int32_t tmp;

    prodSpeed   = (int16_t)((rtu_speed * (int16_t)SPEED_COEFFICIENT) >> 14);
    prodSteer   = (int16_t)((rtu_steer * (int16_t)STEER_COEFFICIENT) >> 14);

    tmp         = prodSpeed - prodSteer;  
    tmp         = CLAMP(tmp, -32768, 32767);  // Overflow protection
    *rty_speedR = (int16_t)(tmp >> 4);        // Convert from fixed-point to int 
    *rty_speedR = CLAMP(*rty_speedR, INPUT_MIN, INPUT_MAX);

    tmp         = prodSpeed + prodSteer;
    tmp         = CLAMP(tmp, -32768, 32767);  // Overflow protection
    *rty_speedL = (int16_t)(tmp >> 4);        // Convert from fixed-point to int
    *rty_speedL = CLAMP(*rty_speedL, INPUT_MIN, INPUT_MAX);
}



/* =========================== Multiple Tap Function =========================== */

  /* multipleTapDet(int16_t u, uint32_t timeNow, MultipleTap *x)
  * This function detects multiple tap presses, such as double tapping, triple tapping, etc.
  * Inputs:       u = int16_t (input signal); timeNow = uint32_t (current time)  
  * Outputs:      x->b_multipleTap (get the output here)
  */
void multipleTapDet(int16_t u, uint32_t timeNow, MultipleTap *x) {
  uint8_t 	b_timeout;
  uint8_t 	b_hyst;
  uint8_t 	b_pulse;
  uint8_t 	z_pulseCnt;
  uint8_t   z_pulseCntRst;
  uint32_t 	t_time; 

  // Detect hysteresis
  if (x->b_hysteresis) {
    b_hyst = (u > MULTIPLE_TAP_LO);
  } else {
    b_hyst = (u > MULTIPLE_TAP_HI);
  }

  // Detect pulse
  b_pulse = (b_hyst != x->b_hysteresis);

  // Save time when first pulse is detected
  if (b_hyst && b_pulse && (x->z_pulseCntPrev == 0)) {
    t_time = timeNow;
  } else {
    t_time = x->t_timePrev;
  }

  // Create timeout boolean
  b_timeout = (timeNow - t_time > MULTIPLE_TAP_TIMEOUT);

  // Create pulse counter
  if ((!b_hyst) && (x->z_pulseCntPrev == 0)) {
    z_pulseCnt = 0U;
  } else {
    z_pulseCnt = b_pulse;
  }

  // Reset counter if we detected complete tap presses OR there is a timeout
  if ((x->z_pulseCntPrev >= MULTIPLE_TAP_NR) || b_timeout) {
    z_pulseCntRst = 0U;
  } else {
    z_pulseCntRst = x->z_pulseCntPrev;
  }
  z_pulseCnt = z_pulseCnt + z_pulseCntRst;

  // Check if complete tap presses are detected AND no timeout
  if ((z_pulseCnt >= MULTIPLE_TAP_NR) && (!b_timeout)) {
    x->b_multipleTap = !x->b_multipleTap;	// Toggle output
  }

  // Update states
  x->z_pulseCntPrev = z_pulseCnt;
  x->b_hysteresis 	= b_hyst;
  x->t_timePrev 	  = t_time;
}


