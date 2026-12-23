// Define to prevent recursive inclusion
#ifndef CONFIG_H
#define CONFIG_H

#include "stm32f1xx_hal.h"

// ############################### VARIANT SELECTION ###############################
#ifndef VARIANT_USART
  #error "Only VARIANT_USART is supported in this firmware"
#endif
// ########################### END OF VARIANT SELECTION ############################


// ############################### DO-NOT-TOUCH SETTINGS ###############################
#define PWM_FREQ            16000     // PWM frequency in Hz / is also used for buzzer
#define DEAD_TIME              48     // PWM deadtime
#define DELAY_IN_MAIN_LOOP    5       // in ms
#define TIMEOUT                20     // number of wrong / missing input commands before emergency off
#define A2BIT_CONV             50     // A to bit for current conversion on ADC. Example: 1 A = 50, 2 A = 100, etc

// ADC conversion time definitions
#define ADC_CONV_TIME_1C5       (14)
#define ADC_CONV_TIME_7C5       (20)
#define ADC_CONV_TIME_13C5      (26)
#define ADC_CONV_TIME_28C5      (41)
#define ADC_CONV_TIME_41C5      (54)
#define ADC_CONV_TIME_55C5      (68)
#define ADC_CONV_TIME_71C5      (84)
#define ADC_CONV_TIME_239C5     (252)

#define ADC_CONV_CLOCK_CYCLES   (ADC_CONV_TIME_7C5)
#define ADC_CLOCK_DIV           (4)
#define ADC_TOTAL_CONV_TIME     (ADC_CLOCK_DIV * ADC_CONV_CLOCK_CYCLES)
// ########################### END OF DO-NOT-TOUCH SETTINGS ############################

// ############################### BOARD VARIANT ###############################
#ifndef BOARD_VARIANT
#define BOARD_VARIANT           0
#endif
// ######################## END OF BOARD VARIANT ###############################

// ############################### BATTERY ###############################
#define BAT_FILT_COEF           655
#define BAT_CALIB_REAL_VOLTAGE  3970
#define BAT_CALIB_ADC           1492
#define BAT_CELLS               10
#define BAT_LVL2_ENABLE         0
#define BAT_LVL1_ENABLE         1
#define BAT_DEAD_ENABLE         1
#define BAT_BLINK_INTERVAL      80
#define BAT_LVL5                (390 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
#define BAT_LVL4                (380 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
#define BAT_LVL3                (370 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
#define BAT_LVL2                (360 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
#define BAT_LVL1                (350 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
#define BAT_DEAD                (337 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
// ######################## END OF BATTERY ###############################

// ############################### TEMPERATURE ###############################
#define TEMP_FILT_COEF          655
#define TEMP_CAL_LOW_ADC        1655
#define TEMP_CAL_LOW_DEG_C      358
#define TEMP_CAL_HIGH_ADC       1588
#define TEMP_CAL_HIGH_DEG_C     489
#define TEMP_WARNING_ENABLE     0
#define TEMP_WARNING            600
#define TEMP_POWEROFF_ENABLE    0
#define TEMP_POWEROFF           650
// ############################### STARTUP DELAY ################################
#define STARTUP_DELAY_MS        500
// ######################## END OF TEMPERATURE ###############################

// ############################### ODOMETRY ######################################
#define ENABLE_ODOMETRY
// ########################### END OF ODOMETRY ###################################

// ############################### MOTOR CONTROL #########################
#define COM_CTRL        0
#define SIN_CTRL        1
#define FOC_CTRL        2
#define OPEN_MODE       0
#define VLT_MODE        1
#define SPD_MODE        2
#define TRQ_MODE        3

#define MOTOR_LEFT_ENA
#define MOTOR_RIGHT_ENA

#define CTRL_TYP_SEL    FOC_CTRL
#define CTRL_MOD_REQ    SPD_MODE
#define DIAG_ENA        1

#define I_MOT_MAX       15
#define I_DC_MAX        17
#define N_MOT_MAX       1000

#define FIELD_WEAK_ENA  0
#define FIELD_WEAK_MAX  5
#define PHASE_ADV_MAX   25
#define FIELD_WEAK_HI   1000
#define FIELD_WEAK_LO   750
// ########################### END OF MOTOR CONTROL ########################

// ############################## DEFAULT SETTINGS ############################
#define CONTROL_TIMEOUT_MS        300
#define BEEPS_BACKWARD            1
#define ADC_MARGIN                100
#define ADC_PROTECT_TIMEOUT       100
#define ADC_PROTECT_THRESH        200

#define DEFAULT_RATE                480
#define DEFAULT_FILTER              6553
#define DEFAULT_SPEED_COEFFICIENT   16384
#define DEFAULT_STEER_COEFFICIENT   8192
// ######################### END OF DEFAULT SETTINGS ##########################

// ############################### BUZZER ENABLE / DISABLE ###############################
#define BUZZER_ENABLED
// ########################### END OF BUZZER ENABLE / DISABLE ###############################

// ############################ VARIANT_USART SETTINGS ############################
#define REQUIRE_EXPLICIT_ARM

// Control UART: choose exactly one of the two sensor-board cables.
// Uncomment CONTROL_SERIAL_USART3 to move control to the right cable (PB10/PB11).
// #define CONTROL_SERIAL_USART3 0
#if !defined(CONTROL_SERIAL_USART2) && !defined(CONTROL_SERIAL_USART3)
  #define CONTROL_SERIAL_USART2 0
#endif

// Feedback UART(s): optional, independent from the control UART.
// By default feedback is sent on the same UART as control.
// #define FEEDBACK_SERIAL_USART2
// #define FEEDBACK_SERIAL_USART3
#if !defined(FEEDBACK_SERIAL_USART2) && !defined(FEEDBACK_SERIAL_USART3)
  #if defined(CONTROL_SERIAL_USART2)
    #define FEEDBACK_SERIAL_USART2
  #else
    #define FEEDBACK_SERIAL_USART3
  #endif
#endif

// Debug UART: must not share a UART with control or feedback.
// #define DEBUG_SERIAL_USART2
// #define DEBUG_SERIAL_USART3

#define PRI_INPUT1             3, -1000, 0, 1000, 0
#define PRI_INPUT2             3, -1000, 0, 1000, 0
#define FLASH_WRITE_KEY        0x1002
// ######################## END OF VARIANT_USART SETTINGS #########################

// ########################### UART SETTINGS ############################
#define SERIAL_START_FRAME      0xABCD
#define SERIAL_POWEROFF_FRAME   0xABCE
#define SERIAL_DIAG_FRAME       0xABCF
#define SERIAL_DIAG_VERSION     1
#define SERIAL_BUFFER_SIZE      256
#define SERIAL_TIMEOUT          160
#ifndef USART2_BAUD
  #define USART2_BAUD           115200
#endif
#define USART2_WORDLENGTH       UART_WORDLENGTH_8B
#ifndef USART3_BAUD
  #define USART3_BAUD           115200
#endif
#define USART3_WORDLENGTH       UART_WORDLENGTH_8B
// ########################### UART SETTINGS ############################

// ############################### APPLY DEFAULT SETTINGS ###############################
#ifndef RATE
  #define RATE DEFAULT_RATE
#endif
#ifndef FILTER
  #define FILTER DEFAULT_FILTER
#endif
#ifndef SPEED_COEFFICIENT
  #define SPEED_COEFFICIENT DEFAULT_SPEED_COEFFICIENT
#endif
#ifndef STEER_COEFFICIENT
  #define STEER_COEFFICIENT DEFAULT_STEER_COEFFICIENT
#endif
#define INPUTS_NR               1
// ########################### END OF APPLY DEFAULT SETTING ############################

// ############################### VALIDATE SETTINGS ###############################
#if defined(CONTROL_SERIAL_USART2) && defined(CONTROL_SERIAL_USART3)
  #error "CONTROL_SERIAL_USART2 and CONTROL_SERIAL_USART3 cannot be used together, choose one."
#endif

#if !defined(CONTROL_SERIAL_USART2) && !defined(CONTROL_SERIAL_USART3)
  #error "Define CONTROL_SERIAL_USART2 or CONTROL_SERIAL_USART3 for the control UART."
#endif

#if defined(CONTROL_SERIAL_USART2) && (CONTROL_SERIAL_USART2 != 0)
  #error "CONTROL_SERIAL_USART2 must be 0 in this single-input build."
#endif

#if defined(CONTROL_SERIAL_USART3) && (CONTROL_SERIAL_USART3 != 0)
  #error "CONTROL_SERIAL_USART3 must be 0 in this single-input build."
#endif

#if defined(DEBUG_SERIAL_USART2) && defined(CONTROL_SERIAL_USART2)
  #error "DEBUG_SERIAL_USART2 conflicts with CONTROL_SERIAL_USART2. Choose another UART for debug."
#endif

#if defined(DEBUG_SERIAL_USART3) && defined(CONTROL_SERIAL_USART3)
  #error "DEBUG_SERIAL_USART3 conflicts with CONTROL_SERIAL_USART3. Choose another UART for debug."
#endif

#if defined(DEBUG_SERIAL_USART2) && defined(FEEDBACK_SERIAL_USART2)
  #error "DEBUG_SERIAL_USART2 conflicts with FEEDBACK_SERIAL_USART2, choose one."
#endif

#if defined(DEBUG_SERIAL_USART3) && defined(FEEDBACK_SERIAL_USART3)
  #error "DEBUG_SERIAL_USART3 conflicts with FEEDBACK_SERIAL_USART3, choose one."
#endif

#if defined(DEBUG_SERIAL_USART2) && defined(DEBUG_SERIAL_USART3)
  #error "DEBUG_SERIAL_USART2 and DEBUG_SERIAL_USART3 cannot be used together, choose one."
#endif
// ############################# END OF VALIDATE SETTINGS ############################

#endif
