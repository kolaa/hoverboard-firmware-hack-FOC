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

// Define to prevent recursive inclusion
#ifndef UTIL_H
#define UTIL_H

#include <stdint.h>
#include "arm_intent.h"


// Rx Structures USART
#if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)
    typedef struct{
      uint16_t  start;
      int16_t   steer;
      int16_t   speed;
      uint16_t  checksum;
    } SerialCommand;
#endif

// Input Structure
typedef struct {
  int16_t   raw;    // raw input
  int16_t   cmd;    // command
  uint8_t   typ;    // type
  uint8_t   typDef; // type Defined
  int16_t   min;    // minimum
  int16_t   mid;    // middle
  int16_t   max;    // maximum
  int16_t   dband;  // deadband
} InputStruct;

// Initialization Functions
void BLDC_Init(void);
void Input_Lim_Init(void);
void Input_Init(void);
void inputControlRxBegin(void);
int  configLoad(void);
void UART_DisableRxErrors(UART_HandleTypeDef *huart);

// General Functions
void iwdgRefresh(void);
extern volatile uint32_t lastMainLoopTick;     // refreshed by the main loop, checked in the interrupts
extern volatile uint32_t lastValidCommandTick; // refreshed only on a validated command, checked in the interrupts
extern volatile uint32_t validCommandCounter;  // number of validated commands (for neutral confirmation)
extern volatile uint8_t  controlTimeoutLatched; // control timeout occurred: neutral required to re-arm
extern volatile uint8_t  buttonInhibit;         // power button sequence in progress: no motor arming
extern volatile uint8_t  armRequested;          // explicit ARM received (REQUIRE_EXPLICIT_ARM)
extern ArmIntent armIntent;                     // logical ARM intent for the MOE owner
void sendArmStateIfChanged(void);
void armStatusService(void);
extern volatile uint32_t uartErrorCount;        // UART hardware error counter
extern volatile uint32_t checksumErrorCount;    // rejected frames due to a bad checksum
extern volatile uint32_t uartDmaOverflowCount;  // circular DMA buffer overrun
extern volatile uint32_t uartDmaRestartCount;   // Rx DMA restarts after an error
extern volatile uint32_t uartOverrunCount;
extern volatile uint32_t uartFramingErrorCount;
extern volatile uint32_t uartNoiseErrorCount;
extern volatile uint32_t uartParityErrorCount;
extern volatile uint32_t uartValidFrameCount;
extern volatile uint32_t armAckOverflowCount;
extern volatile uint16_t resetReason;           // last MCU reset cause
extern uint16_t          focMaxUs;              // max FOC interrupt duration [us] (1 s window)
extern uint16_t          focPeakUs;             // max FOC interrupt duration [us] since boot
extern uint16_t          loopMaxUs;             // max main loop duration [us] (1 s window)
extern volatile uint32_t loopMaxCycles;         // max main loop duration [CPU cycles]
extern volatile uint32_t focMaxCycles;          // max FOC interrupt duration [CPU cycles]
extern volatile uint32_t focPeakCycles;
extern volatile uint32_t focBudgetCycles;
extern volatile uint16_t focOverrunCount;
extern uint8_t           controlState;          // arming state machine state
extern volatile uint16_t consecutiveNeutralFrames;
extern volatile uint32_t neutralStartTick;
void noteControlFrame(int16_t cmd1, int16_t cmd2);
void resetNeutralConfirmation(void);
void readResetReason(void);
void noteValidCommand(void);
void setMotorCommands(int16_t left, int16_t right);
void poweronMelody(void);
void beepCount(uint8_t cnt, uint8_t freq, uint8_t pattern);
void beepLong(uint8_t freq);
void beepShort(uint8_t freq);
void beepShortMany(uint8_t cnt, int8_t dir);
void calcAvgSpeed(void);
int  checkInputType(int16_t min, int16_t mid, int16_t max);

// Input Functions
void calcInputCmd(InputStruct *in, int16_t out_min, int16_t out_max);
void readInputRaw(void);
void handleTimeout(void);
void readCommand(void);
#if defined(CONTROL_SERIAL_USART2)
extern volatile uint8_t usart2_rx_pending;
extern volatile uint8_t usart2_rx_error;
void usart2_rx_recover(void);
void usart2_rx_check(void);
#endif
#if defined(CONTROL_SERIAL_USART3)
extern volatile uint8_t usart3_rx_pending;
extern volatile uint8_t usart3_rx_error;
void usart3_rx_recover(void);
void usart3_rx_check(void);
#endif
#if defined(CONTROL_SERIAL_USART2) || defined(CONTROL_SERIAL_USART3)
uint8_t usart_process_command(SerialCommand *command_in, SerialCommand *command_out, uint8_t usart_idx);
#endif

// Poweroff Functions
void poweroff(uint8_t reason);
void sendPoweroffStatus(uint8_t reason);
void sendDiagnostics(uint8_t type);

// Filtering Functions
void filtLowPass32(int32_t u, uint16_t coef, int32_t *y);
void rateLimiter16(int16_t u, int16_t rate, int16_t *y);
void mixerFcn(int16_t rtu_speed, int16_t rtu_steer, int16_t *rty_speedR, int16_t *rty_speedL);

#endif

