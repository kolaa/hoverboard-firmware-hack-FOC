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
#include "config_store.h"
#include "util.h"
#include "frame_parser.h"
#include "dma_ring.h"
#include "control_rx.h"
#include "power_output_runtime.h"
#include "arm_session.h"
#include "crc16.h"
#include "BLDC_controller.h"
#include "rtwtypes.h"

/* =========================== Variable Definitions =========================== */

//------------------------------------------------------------------------
// Global variables set externally
//------------------------------------------------------------------------
extern volatile adc_buf_t adc_buffer;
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

extern volatile uint8_t  timeoutFlgGen; // global flag for general timeout counter
extern volatile uint32_t main_loop_counter;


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
InputStruct input1[INPUTS_NR] = { {0, 0, 0, PRI_INPUT1} };
InputStruct input2[INPUTS_NR] = { {0, 0, 0, PRI_INPUT2} };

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
/* The virtual address table lives in config_store.c (single source of truth). */


//------------------------------------------------------------------------
// Local variables
//------------------------------------------------------------------------
static int16_t INPUT_MAX;             // [-] Input target maximum limitation
static int16_t INPUT_MIN;             // [-] Input target minimum limitation

#if defined(CONTROL_SERIAL_USART2)
static uint8_t  rx_buffer_L[SERIAL_BUFFER_SIZE];      // USART Rx DMA circular buffer
static uint32_t rx_buffer_L_len = ARRAY_LEN(rx_buffer_L);
volatile uint8_t usart2_rx_pending = 0;               // set by the USART2 IDLE ISR, processed in the main loop
static ControlRx usart2_ctrlRx;                       // control RX starts only at the readiness boundary
static uint16_t timeoutCntSerial_L = SERIAL_TIMEOUT;  // Timeout counter for Rx Serial command
static uint8_t  timeoutFlgSerial_L = 0;               // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)
#endif

#if defined(CONTROL_SERIAL_USART3)
static uint8_t  rx_buffer_R[SERIAL_BUFFER_SIZE];      // USART Rx DMA circular buffer
static uint32_t rx_buffer_R_len = ARRAY_LEN(rx_buffer_R);
volatile uint8_t usart3_rx_pending = 0;               // set by the USART3 IDLE ISR, processed in the main loop
static ControlRx usart3_ctrlRx;                       // control RX starts only at the readiness boundary
static uint16_t timeoutCntSerial_R = SERIAL_TIMEOUT;  // Timeout counter for Rx Serial command
static uint8_t  timeoutFlgSerial_R = 0;               // Timeout Flag for Rx Serial command: 0 = OK, 1 = Problem detected (line disconnected or wrong Rx data)
#endif

#if defined(CONTROL_SERIAL_USART2)
static SerialCommand commandL;
static SerialCommand commandL_raw;
static uint32_t commandL_len = sizeof(commandL);
#endif

#if defined(CONTROL_SERIAL_USART3)
static SerialCommand commandR;
static SerialCommand commandR_raw;
static uint32_t commandR_len = sizeof(commandR);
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

/* Load the saved configuration. Kept out of Input_Init so the startup code can
 * decide on its own whether the EEPROM result is trustworthy before it enables
 * any command handler. Returns 0 if the read-only store reported an ambiguous
 * or invalid legacy state; no Flash write, unlock or format is performed. */
int configLoad(void) {
  int ok = 1;

  if (!config_store_load()) {
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
      printf("CONFIG_INVALID: EEPROM state=%s\r\n",
             config_store_status_name(config_store_status()));
    #endif
    return 0;
  }
  config_usart_snapshot_t snap;
  if (config_store_get_usart_snapshot(&snap)) {
    #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
      printf("Using the configuration from EEprom\r\n");
    #endif
    /* Complete validated snapshot: apply both motors and all channels at once. */
    rtP_Left.i_max = snap.i_max_left;
    rtP_Right.i_max = snap.i_max_right;
    rtP_Left.n_max = snap.n_max_left;
    rtP_Right.n_max = snap.n_max_right;
    for (uint8_t i=0; i<snap.input_count; i++) {
      input1[i].typ = snap.input_typ[i][0];
      input1[i].min = snap.input_min[i][0];
      input1[i].mid = snap.input_mid[i][0];
      input1[i].max = snap.input_max[i][0];
      input2[i].typ = snap.input_typ[i][1];
      input2[i].min = snap.input_min[i][1];
      input2[i].mid = snap.input_mid[i][1];
      input2[i].max = snap.input_max[i][1];
    }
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
    }
  }
  #if defined(DEBUG_SERIAL_USART2) || defined(DEBUG_SERIAL_USART3)
    for (uint8_t i=0; i<INPUTS_NR; i++) {
      printf("Limits Input1: TYP:%i MIN:%i MID:%i MAX:%i\r\nLimits Input2: TYP:%i MIN:%i MID:%i MAX:%i\r\n",
        input1[i].typ, input1[i].min, input1[i].mid, input1[i].max,
        input2[i].typ, input2[i].min, input2[i].mid, input2[i].max);
    }
  #endif
  /* USART ARM policy is applied by main through config_store_arm_allowed(). */

  return ok;
}

void Input_Init(void) {
  #if defined(DEBUG_SERIAL_USART2) || defined(CONTROL_SERIAL_USART2) || defined(FEEDBACK_SERIAL_USART2)
    UART2_Init();
  #endif
  #if defined(DEBUG_SERIAL_USART3) || defined(CONTROL_SERIAL_USART3) || defined(FEEDBACK_SERIAL_USART3)
    UART3_Init();
  #endif
  /* Control RX is started later, at the readiness boundary
   * (inputControlRxStart), so commands from the startup phase are never
   * consumed. */
  #if defined(CONTROL_SERIAL_USART2)
    ControlRx_Init(&usart2_ctrlRx);
  #endif
  #if defined(CONTROL_SERIAL_USART3)
    ControlRx_Init(&usart3_ctrlRx);
  #endif
}

/**
  * @brief  Disable Rx Errors detection interrupts on UART peripheral (since we do not want DMA to be stopped)
  *         The incorrect data will be filtered based on the START_FRAME and checksum.
  * @param  huart: UART handle.
  * @retval None
  */
#if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)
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
 * Check Input Type
 * This function identifies the input type: 0: Disabled, 1: Normal Pot, 2: Middle Resting Pot
 */
int checkInputType(int16_t min, int16_t mid, int16_t max){

  int type = 0;  
  int16_t threshold = 200;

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
    #if defined(CONTROL_SERIAL_USART2)
    if (inIdx == CONTROL_SERIAL_USART2) {
      input1[inIdx].raw = commandL.steer;
      input2[inIdx].raw = commandL.speed;
    }
    #endif
    #if defined(CONTROL_SERIAL_USART3)
    if (inIdx == CONTROL_SERIAL_USART3) {
      input1[inIdx].raw = commandR.steer;
      input2[inIdx].raw = commandR.speed;
    }
    #endif
}

 /*
 * Function to handle the serial input timeout
 */
void handleTimeout(void) {
    #if defined(CONTROL_SERIAL_USART2)
      if (timeoutCntSerial_L++ >= SERIAL_TIMEOUT) {
        timeoutFlgSerial_L = 1;
        timeoutCntSerial_L = SERIAL_TIMEOUT;
      }
      timeoutFlgSerial = timeoutFlgSerial_L;
    #endif
    #if defined(CONTROL_SERIAL_USART3)
      if (timeoutCntSerial_R++ >= SERIAL_TIMEOUT) {
        timeoutFlgSerial_R = 1;
        timeoutCntSerial_R = SERIAL_TIMEOUT;
      }
      timeoutFlgSerial = timeoutFlgSerial_R;
    #endif

    // In case of timeout bring the system to a Safe State
    if (timeoutFlgADC || timeoutFlgSerial || timeoutFlgGen) {
      ctrlModReq  = OPEN_MODE;
      input1[inIdx].cmd  = 0;
      input2[inIdx].cmd  = 0;
    } else {
      ctrlModReq  = ctrlModReqRaw;
    }
}

 /*
 * Function to calculate the command to the motors. This function also manages:
 * - timeout detection
 * - MIN/MAX limitations and deadband
 */
void readCommand(void) {
    readInputRaw();
    calcInputCmd(&input1[inIdx], INPUT_MIN, INPUT_MAX);
    calcInputCmd(&input2[inIdx], INPUT_MIN, INPUT_MAX);
    handleTimeout();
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

  /* ARM is refused until the configuration is trusted; DISARM is always
   * processed and acknowledged as the safe state. */
  if (cmd->command != ARM_CMD_DISARM && !config_store_arm_allowed()) {
    armRequested = 0;
    enable = 0;
    sendArmStatus(ARM_STATE_DISARMED, cmd->command, ARM_RESULT_REJECTED,
                  ARM_REASON_NO_INPUT, cmd->session_id, cmd->sequence);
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
#if defined(CONTROL_SERIAL_USART2)
static DmaRingReader usart2_ring = {0};          // absolute read position in the DMA buffer
static volatile uint32_t usart2_dma_wraps = 0;   // completed DMA buffer turns
volatile uint8_t usart2_rx_error = 0;
static FrameParser usart2_parser;
static uint8_t     usart2_parser_ready = 0;
static FrameParser usart2_armParser;
#endif
#if defined(CONTROL_SERIAL_USART3)
static DmaRingReader usart3_ring = {0};          // absolute read position in the DMA buffer
static volatile uint32_t usart3_dma_wraps = 0;   // completed DMA buffer turns
volatile uint8_t usart3_rx_error = 0;
static FrameParser usart3_parser;
static uint8_t     usart3_parser_ready = 0;
static FrameParser usart3_armParser;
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

/* (Re)initialize the USART parsers after an error */
#if defined(CONTROL_SERIAL_USART2)
static void usart2_parserSetup(void) {
  FrameParser_Init(&usart2_parser, (uint8_t)SERIAL_START_FRAME, (uint8_t)(SERIAL_START_FRAME >> 8), commandL_len);
  FrameParser_Init(&usart2_armParser, (uint8_t)ARM_CMD_FRAME, (uint8_t)(ARM_CMD_FRAME >> 8), sizeof(SerialArmCommand));
  usart2_parser_ready = 1;
}
#endif

#if defined(CONTROL_SERIAL_USART3)
static void usart3_parserSetup(void) {
  FrameParser_Init(&usart3_parser, (uint8_t)SERIAL_START_FRAME, (uint8_t)(SERIAL_START_FRAME >> 8), commandR_len);
  FrameParser_Init(&usart3_armParser, (uint8_t)ARM_CMD_FRAME, (uint8_t)(ARM_CMD_FRAME >> 8), sizeof(SerialArmCommand));
  usart3_parser_ready = 1;
}
#endif

/* Restart the USART Rx DMA after a UART/DMA error (called from the main loop) */
#if defined(CONTROL_SERIAL_USART2)
void usart2_rx_recover(void) {
  usart2_rx_error = 0;
  uartDmaRestartCount++;
  __HAL_UART_CLEAR_PEFLAG(&huart2);
  (void)HAL_UART_AbortReceive(&huart2);
  usart2_ring.readAbs = 0;
  usart2_dma_wraps    = 0;
  usart2_parserSetup();
  int started = (HAL_UART_Receive_DMA(&huart2, (uint8_t *)rx_buffer_L, rx_buffer_L_len) == HAL_OK);
  if (started) {
    UART_DisableRxErrors(&huart2);
  } else {
    usart2_rx_error = 1;                 // retry in the next main loop
  }
  if (started) ControlRx_Open(&usart2_ctrlRx); else ControlRx_Close(&usart2_ctrlRx);
  /* A restart is a new boundary: the old ARM/neutral permission is void. */
  inputControlRxRecover(&controlPermission, started);
  resetNeutralConfirmation();
  armRequested = 0;
}
#endif

#if defined(CONTROL_SERIAL_USART3)
void usart3_rx_recover(void) {
  usart3_rx_error = 0;
  uartDmaRestartCount++;
  __HAL_UART_CLEAR_PEFLAG(&huart3);
  (void)HAL_UART_AbortReceive(&huart3);
  usart3_ring.readAbs = 0;
  usart3_dma_wraps    = 0;
  usart3_parserSetup();
  int started = (HAL_UART_Receive_DMA(&huart3, (uint8_t *)rx_buffer_R, rx_buffer_R_len) == HAL_OK);
  if (started) {
    UART_DisableRxErrors(&huart3);
  } else {
    usart3_rx_error = 1;                 // retry in the next main loop
  }
  if (started) ControlRx_Open(&usart3_ctrlRx); else ControlRx_Close(&usart3_ctrlRx);
  /* A restart is a new boundary: the old ARM/neutral permission is void. */
  inputControlRxRecover(&controlPermission, started);
  resetNeutralConfirmation();
  armRequested = 0;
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
    #if defined(CONTROL_SERIAL_USART2)
    if (fullTransfer) usart2_dma_wraps++;
    usart2_rx_pending = 1;
    #endif
  } else if (huart->Instance == USART3) {
    #if defined(CONTROL_SERIAL_USART3)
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
    #if defined(CONTROL_SERIAL_USART2)
    usart2_rx_error = 1;
    #endif
  } else if (huart->Instance == USART3) {
    #if defined(CONTROL_SERIAL_USART3)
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
  #if defined(CONTROL_SERIAL_USART2)
  if (!ControlRx_IsOpen(&usart2_ctrlRx)) return;   /* before the readiness boundary */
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

  if (!usart2_parser_ready) {
    usart2_parserSetup();
  }

  if (overflow) {                                                      // more than a full buffer lost
    uartDmaOverflowCount++;
    resetNeutralConfirmation();                                        // the lost commands are unknown
    FrameParser_Reset(&usart2_parser);
  }

  if (n > 0) {
    uint32_t first = MIN(n, rx_buffer_L_len - start);                   // bytes until the end of the ring
    usartFeedCommand(&usart2_parser, &usart2_armParser, &rx_buffer_L[start], first, 2);
    if (n > first) usartFeedCommand(&usart2_parser, &usart2_armParser, &rx_buffer_L[0], n - first, 2);
  }
  #endif
}


/*
 * Check for new data received on USART3 with DMA: refactored function from https://github.com/MaJerle/stm32-usart-uart-dma-rx-tx
 * - this function is called from the main loop (pending flag raised by the IDLE interrupt)
 */
void usart3_rx_check(void)
{
  #if defined(CONTROL_SERIAL_USART3)
  if (!ControlRx_IsOpen(&usart3_ctrlRx)) return;   /* before the readiness boundary */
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

  if (!usart3_parser_ready) {
    usart3_parserSetup();
  }

  if (overflow) {                                                      // more than a full buffer lost
    uartDmaOverflowCount++;
    resetNeutralConfirmation();                                        // the lost commands are unknown
    FrameParser_Reset(&usart3_parser);
  }

  if (n > 0) {
    uint32_t first = MIN(n, rx_buffer_R_len - start);                   // bytes until the end of the ring
    usartFeedCommand(&usart3_parser, &usart3_armParser, &rx_buffer_R[start], first, 3);
    if (n > first) usartFeedCommand(&usart3_parser, &usart3_armParser, &rx_buffer_R[0], n - first, 3);
  }
  #endif
}

/*
 * Process command Rx data
 * - if the command_in data is valid (correct START_FRAME and checksum) copy the command_in to command_out
 */
#if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)
uint8_t usart_process_command(SerialCommand *command_in, SerialCommand *command_out, uint8_t usart_idx)
{
  uint16_t checksum;
  if (command_in->start == SERIAL_START_FRAME) {
    checksum = (uint16_t)(command_in->start ^ command_in->steer ^ command_in->speed);
    if (command_in->checksum == checksum) {
      *command_out = *command_in;
      noteControlFrame(command_in->steer, command_in->speed);
      if (usart_idx == 2) {             // Control USART2
        #ifdef CONTROL_SERIAL_USART2
        timeoutFlgSerial_L = 0;         // Clear timeout flag
        timeoutCntSerial_L = 0;         // Reset timeout counter
        #endif
      } else if (usart_idx == 3) {      // Control USART3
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
  return 0;
}
#endif

void poweroff(uint8_t reason) {
  enable = 0;
  /* Invalidate the permission, then force the power stage off immediately
   * instead of waiting for the next FOC interrupt. */
  PowerOutput_Revoke();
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
  buzzerFreq = 0;   // no power latch to cut the supply: stop the buzzer before waiting
  /* Terminal state: keep the watchdog alive, a reset would restart the board */
  while(1) {
    iwdgRefresh();
    HAL_Delay(100);
  }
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




