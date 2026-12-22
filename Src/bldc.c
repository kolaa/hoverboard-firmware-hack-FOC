/*
* This file implements FOC motor control.
* This control method offers superior performanace
* compared to previous cummutation method. The new method features:
* ► reduced noise and vibrations
* ► smooth torque output
* ► improved motor efficiency -> lower energy consumption
*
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

#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "util.h"
#include "board_safety.h"
#include "board_startup.h"
#include "power_output_runtime.h"

// Matlab includes and defines - from auto-code generation
// ###############################################################################
#include "BLDC_controller.h"           /* Model's header file */
#include "rtwtypes.h"

extern RT_MODEL *const rtM_Left;
extern RT_MODEL *const rtM_Right;

extern DW   rtDW_Left;                  /* Observable states */
extern ExtU rtU_Left;                   /* External inputs */
extern ExtY rtY_Left;                   /* External outputs */
extern P    rtP_Left;

extern DW   rtDW_Right;                 /* Observable states */
extern ExtU rtU_Right;                  /* External inputs */
extern ExtY rtY_Right;                  /* External outputs */
// ###############################################################################

static int16_t pwm_margin;              /* This margin allows to have a window in the PWM signal for proper FOC Phase currents measurement */

extern uint8_t ctrlModReq;
static int16_t curDC_max = (I_DC_MAX * A2BIT_CONV);
int16_t curL_phaA = 0, curL_phaB = 0, curL_DC = 0;
int16_t curR_phaB = 0, curR_phaC = 0, curR_DC = 0;

volatile int pwml = 0;
volatile int pwmr = 0;

extern volatile adc_buf_t adc_buffer;
extern uint8_t timeoutFlgADC;
extern uint8_t timeoutFlgSerial;
extern uint8_t timeoutFlgGen;
extern volatile uint16_t consecutiveNeutralFrames;
extern volatile uint32_t lastValidCommandTick;

uint8_t buzzerFreq          = 0;
uint8_t buzzerPattern       = 0;
uint8_t buzzerCount         = 0;
volatile uint32_t buzzerTimer = 0;
volatile uint32_t lastFocTick = 0;      // HAL tick of the last FOC interrupt (checked in SysTick)
volatile uint32_t focMaxCycles  = 0;    // max duration of the FOC interrupt in CPU cycles (1 s window)
volatile uint32_t focPeakCycles = 0;    // max duration since boot
volatile uint16_t focOverrunCount = 0;  // number of FOC interrupts above the time budget

/* FOC interrupt timing: full handler, including the early return paths.
 * Time budget = CPU clock / FOC frequency (64 MHz / 16 kHz = 4000 cycles = 62.5 us).
 * The value is computed in main after the clock configuration. */
volatile uint32_t focBudgetCycles = 4000;
/* Upper bound reserved for the MOE owner after the deadline check. */
#define FOC_MOE_OWNER_RESERVE_CYCLES 200u
#define FOC_TIMING_START()  uint32_t focT0 = DWT->CYCCNT
#define FOC_TIMING_END()    do { \
    uint32_t focDt_ = DWT->CYCCNT - focT0; \
    if (focDt_ > focMaxCycles)  focMaxCycles  = focDt_; \
    if (focDt_ > focPeakCycles) focPeakCycles = focDt_; \
    if (focDt_ > focBudgetCycles) focOverrunCount++; \
  } while (0)
static uint8_t  buzzerPrev  = 0;
static uint8_t  buzzerIdx   = 0;
static uint16_t buzzerToneCnt    = 0;   // replaces the modulo operations in the ISR
static uint32_t buzzerPatternCnt = 0;
static uint16_t batFiltCnt       = 0;

uint8_t        enable       = 0;        // initially motors are disabled for SAFETY
static uint8_t enableFin    = 0;

static const uint16_t pwm_res  = 64000000 / 2 / PWM_FREQ; // = 2000

static uint16_t offsetcount = 0;
static int16_t offsetrlA    = 2000;
static int16_t offsetrlB    = 2000;
static int16_t offsetrrB    = 2000;
static int16_t offsetrrC    = 2000;
static int16_t offsetdcl    = 2000;
static int16_t offsetdcr    = 2000;

int16_t        batVoltage       = (400 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE;
static int32_t batVoltageFixdt  = (400 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE << 16;  // Fixed-point filter output initialized at 400 V*100/cell = 4 V/cell converted to fixed-point

#ifdef ENABLE_ODOMETRY
int16_t odom_l = 0;
int16_t odom_r = 0;

static uint16_t wp_l_prev = 0;
static uint16_t wp_r_prev = 0;

static int16_t hallTickModulo(int16_t m, int16_t n) {
  return (((m % n) + n) % n);
}

static int16_t hallTickDirection(int16_t prev, int16_t curr) {
  static const uint16_t dir_lut[6] = {0, -1, -2, 0, 2, 1};
  return dir_lut[hallTickModulo(prev - curr, 6)];
}
#endif

// =================================
// DMA interrupt frequency =~ 16 kHz
// =================================
void DMA1_Channel1_IRQHandler(void) {

  DMA1->IFCR = DMA_IFCR_CTCIF1;
  lastFocTick = HAL_GetTick();
  FOC_TIMING_START();
  // HAL_GPIO_WritePin(LED_PORT, LED_PIN, 1);
  // HAL_GPIO_TogglePin(LED_PORT, LED_PIN);

  if(offsetcount < 2000) {  // calibrate ADC offsets
    offsetcount++;
    offsetrlA = (adc_buffer.rlA + offsetrlA) / 2;
    offsetrlB = (adc_buffer.rlB + offsetrlB) / 2;
    offsetrrB = (adc_buffer.rrB + offsetrrB) / 2;
    offsetrrC = (adc_buffer.rrC + offsetrrC) / 2;
    offsetdcl = (adc_buffer.dcl + offsetdcl) / 2;
    offsetdcr = (adc_buffer.dcr + offsetdcr) / 2;
    PowerOutput_Inhibit();       /* calibration revokes and never enables */
    FOC_TIMING_END();
    return;
  }

  if (++batFiltCnt >= 1000) {  // Filter battery voltage at a slower sampling rate
    batFiltCnt = 0;
    filtLowPass32(adc_buffer.batt1, BAT_FILT_COEF, &batVoltageFixdt);
    batVoltage = (int16_t)(batVoltageFixdt >> 16);  // convert fixed-point to integer
  }

  // Get Left motor currents
  curL_phaA = (int16_t)(offsetrlA - adc_buffer.rlA);
  curL_phaB = (int16_t)(offsetrlB - adc_buffer.rlB);
  curL_DC   = (int16_t)(offsetdcl - adc_buffer.dcl);
  
  // Get Right motor currents
  curR_phaB = (int16_t)(offsetrrB - adc_buffer.rrB);
  curR_phaC = (int16_t)(offsetrrC - adc_buffer.rrC);
  curR_DC   = (int16_t)(offsetdcr - adc_buffer.dcr);

  /* Independent control timeout: the main loop refreshes lastMainLoopTick and
   * the input handlers refresh lastValidCommandTick. This runs in the FOC
   * interrupt, so neither a hung main loop nor a lost command can keep the
   * motors driving. The event is latched until a neutral re-arm (see main.c). */
  uint8_t mainLoopStale  = ((HAL_GetTick() - lastMainLoopTick)    > CONTROL_TIMEOUT_MS);
  uint8_t commandStale   = ((HAL_GetTick() - lastValidCommandTick) > CONTROL_TIMEOUT_MS);
  uint8_t controlTimedOut = mainLoopStale || commandStale;
  if (controlTimedOut && enable) {
    controlTimeoutLatched = 1;
  }

  /* One predicate for both the controller enable and the MOE owner: no
   * divergence between what the FOC uses and what authorizes the bridges. */
  uint8_t adcDmaError = (DMA1->ISR & DMA_ISR_TEIF1) ? 1 : 0;
  (void)board_startup_power_verify();
  /* Sticky: a dip seen here stays a fault even if the supply recovers. */
  uint8_t powerOk = (uint8_t)board_startup_power_is_ok();

  power_output_inputs_t poi;
  poi.armValid        = (enable && !controlTimeoutLatched && !mainLoopStale &&
                         !commandStale && !buttonInhibit &&
                         board_safety_allow_enable(1)) ? 1 : 0;
  #ifdef VARIANT_TRANSPOTTER
  /* Analog control has no neutral stick position: a fresh valid frame is the
   * neutral equivalent required before the first enable. */
  poi.neutralFresh    = (timeoutFlgGen == 0) ? 1 : 0;
  #else
  poi.neutralFresh    = (consecutiveNeutralFrames > 0) ? 1 : 0;
  #endif
  poi.inputsValid     = (!timeoutFlgADC && !timeoutFlgSerial && !timeoutFlgGen &&
                         !mainLoopStale && !commandStale && !buttonInhibit) ? 1 : 0;
  poi.noFault         = (rtY_Left.z_errCode || rtY_Right.z_errCode) ? 0 : 1;
  poi.powerOk         = powerOk;
  poi.adcFresh        = (!timeoutFlgADC && !adcDmaError) ? 1 : 0;
  poi.calibrationDone = (offsetcount >= 2000) ? 1 : 0;
  poi.deadlineOk      = (uint8_t)power_output_deadline_ok(DWT->CYCCNT - focT0, focBudgetCycles, FOC_MOE_OWNER_RESERVE_CYCLES);
  poi.leftCurrent     = (uint16_t)ABS(curL_DC);
  poi.rightCurrent    = (uint16_t)ABS(curR_DC);
  poi.currentLimit    = (uint16_t)curDC_max;

  uint8_t predicateOk = poi.armValid && poi.inputsValid && poi.noFault && poi.powerOk &&
                        poi.adcFresh && poi.calibrationDone && poi.deadlineOk;
  enableFin = PowerOutput_Armed() && predicateOk;

  // Disable PWM when current limit is reached (current chopping).
  // This is Level 2 current protection (Level 1 is I_MOT_MAX in the controller).
  // Inhibit immediately, before the expensive controller math. Re-enabling is
  // done by the MOE owner only after the whole predicate was rechecked.
  if (poi.leftCurrent > poi.currentLimit || poi.rightCurrent > poi.currentLimit) {
    PowerOutput_Chop();   /* classifies the clear as CURRENT_LIMIT */
  }

  // Create square wave for buzzer and more
  buzzerTimer++;
#ifdef BUZZER_ENABLED
  /* All timing is done with counters instead of % and / in the ISR */
  uint32_t buzzerPatternPeriod = 5000UL * ((uint32_t)buzzerPattern + 1);
  if (++buzzerPatternCnt >= buzzerPatternPeriod) {
    buzzerPatternCnt = 0;
  }
  if (buzzerFreq != 0 && buzzerPatternCnt < 5000) {
    if (buzzerPrev == 0) {
      buzzerPrev = 1;
      if (++buzzerIdx > (buzzerCount + 2)) {    // pause 2 periods
        buzzerIdx = 1;
      }
    }
    if (++buzzerToneCnt >= buzzerFreq) {
      buzzerToneCnt = 0;
      if (buzzerIdx <= buzzerCount || buzzerCount == 0) {
        HAL_GPIO_TogglePin(BUZZER_PORT, BUZZER_PIN);
      }
    }
  } else if (buzzerPrev) {
      HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
      buzzerPrev = 0;
  }
#endif

  // Adjust pwm_margin depending on the selected Control Type
  if (rtP_Left.z_ctrlTypSel == FOC_CTRL) {
    pwm_margin = 110;
  } else {
    pwm_margin = 0;
  }

  // ############################### MOTOR CONTROL ###############################

  int ul, vl, wl;
  int ur, vr, wr;
  static boolean_T OverrunFlag = false;

  /* Check for overrun */
  if (OverrunFlag) {
    PowerOutput_KeepOff();
    FOC_TIMING_END();
    return;
  }
  OverrunFlag = true;

  // ========================= LEFT MOTOR ============================ 
    // Get hall sensors values
    uint8_t hall_ul = !(LEFT_HALL_U_PORT->IDR & LEFT_HALL_U_PIN);
    uint8_t hall_vl = !(LEFT_HALL_V_PORT->IDR & LEFT_HALL_V_PIN);
    uint8_t hall_wl = !(LEFT_HALL_W_PORT->IDR & LEFT_HALL_W_PIN);

    /* Set motor inputs here */
    rtU_Left.b_motEna     = enableFin;
    rtU_Left.z_ctrlModReq = ctrlModReq;  
    rtU_Left.r_inpTgt     = (controlTimedOut || controlTimeoutLatched) ? 0 : pwml;
    rtU_Left.b_hallA      = hall_ul;
    rtU_Left.b_hallB      = hall_vl;
    rtU_Left.b_hallC      = hall_wl;
    rtU_Left.i_phaAB      = curL_phaA;
    rtU_Left.i_phaBC      = curL_phaB;
    rtU_Left.i_DCLink     = curL_DC;
    // rtU_Left.a_mechAngle   = ...; // Angle input in DEGREES [0,360] in fixdt(1,16,4) data type. If `angle` is float use `= (int16_t)floor(angle * 16.0F)` If `angle` is integer use `= (int16_t)(angle << 4)`
    
    /* Step the controller */
    #ifdef MOTOR_LEFT_ENA    
    BLDC_controller_step(rtM_Left);
    #endif

    /* Get motor outputs here */
    ul            = rtY_Left.DC_phaA;
    vl            = rtY_Left.DC_phaB;
    wl            = rtY_Left.DC_phaC;
  // errCodeLeft  = rtY_Left.z_errCode;
  // motSpeedLeft = rtY_Left.n_mot;
  // motAngleLeft = rtY_Left.a_elecAngle;

#ifdef ENABLE_ODOMETRY
    // Hall sensor tick counter (left)
    uint8_t encoding = (uint8_t)((hall_ul << 2) + (hall_vl << 1) + hall_wl);
    int wheel_pos = rtConstP.vec_hallToPos_Value[encoding];
    odom_l = hallTickModulo(odom_l + hallTickDirection(wp_l_prev, wheel_pos), 9000);
    wp_l_prev = wheel_pos;
#endif

    /* Apply commands only once the MOE owner confirmed the enable. During
     * preparation the owner owns the CCR set (safe mid value). */
    if (PowerOutput_Armed()) {
      LEFT_TIM->LEFT_TIM_U    = (uint16_t)CLAMP(ul + pwm_res / 2, pwm_margin, pwm_res-pwm_margin);
      LEFT_TIM->LEFT_TIM_V    = (uint16_t)CLAMP(vl + pwm_res / 2, pwm_margin, pwm_res-pwm_margin);
      LEFT_TIM->LEFT_TIM_W    = (uint16_t)CLAMP(wl + pwm_res / 2, pwm_margin, pwm_res-pwm_margin);
    }
  // =================================================================
  

  // ========================= RIGHT MOTOR ===========================  
    // Get hall sensors values
    uint8_t hall_ur = !(RIGHT_HALL_U_PORT->IDR & RIGHT_HALL_U_PIN);
    uint8_t hall_vr = !(RIGHT_HALL_V_PORT->IDR & RIGHT_HALL_V_PIN);
    uint8_t hall_wr = !(RIGHT_HALL_W_PORT->IDR & RIGHT_HALL_W_PIN);

    /* Set motor inputs here */
    rtU_Right.b_motEna      = enableFin;
    rtU_Right.z_ctrlModReq  = ctrlModReq;
    rtU_Right.r_inpTgt      = (controlTimedOut || controlTimeoutLatched) ? 0 : pwmr;
    rtU_Right.b_hallA       = hall_ur;
    rtU_Right.b_hallB       = hall_vr;
    rtU_Right.b_hallC       = hall_wr;
    rtU_Right.i_phaAB       = curR_phaB;
    rtU_Right.i_phaBC       = curR_phaC;
    rtU_Right.i_DCLink      = curR_DC;
    // rtU_Right.a_mechAngle   = ...; // Angle input in DEGREES [0,360] in fixdt(1,16,4) data type. If `angle` is float use `= (int16_t)floor(angle * 16.0F)` If `angle` is integer use `= (int16_t)(angle << 4)`
    
    /* Step the controller */
    #ifdef MOTOR_RIGHT_ENA
    BLDC_controller_step(rtM_Right);
    #endif

    /* Get motor outputs here */
    ur            = rtY_Right.DC_phaA;
    vr            = rtY_Right.DC_phaB;
    wr            = rtY_Right.DC_phaC;
 // errCodeRight  = rtY_Right.z_errCode;
 // motSpeedRight = rtY_Right.n_mot;
 // motAngleRight = rtY_Right.a_elecAngle;

#ifdef ENABLE_ODOMETRY
    // Hall sensor tick counter (right)
    encoding = (uint8_t)((hall_ur << 2) + (hall_vr << 1) + hall_wr);
    wheel_pos = rtConstP.vec_hallToPos_Value[encoding];
    odom_r = hallTickModulo(odom_r - hallTickDirection(wp_r_prev, wheel_pos), 9000);
    wp_r_prev = wheel_pos;
#endif

    /* Apply commands only once the MOE owner confirmed the enable. */
    if (PowerOutput_Armed()) {
      RIGHT_TIM->RIGHT_TIM_U  = (uint16_t)CLAMP(ur + pwm_res / 2, pwm_margin, pwm_res-pwm_margin);
      RIGHT_TIM->RIGHT_TIM_V  = (uint16_t)CLAMP(vr + pwm_res / 2, pwm_margin, pwm_res-pwm_margin);
      RIGHT_TIM->RIGHT_TIM_W  = (uint16_t)CLAMP(wr + pwm_res / 2, pwm_margin, pwm_res-pwm_margin);
    }
  // =================================================================

  /* MOE owner: decide with fresh inputs, then prepare/confirm/raise or clear.
   * This runs after the CCR writes so the first enable never uses old CCRs. */
  /* Re-evaluate the deadline after the full FOC path before the owner acts. */
  poi.deadlineOk = (uint8_t)power_output_deadline_ok(DWT->CYCCNT - focT0, focBudgetCycles, FOC_MOE_OWNER_RESERVE_CYCLES);
  PowerOutput_FocStep(&poi);

  /* Indicate task complete */
  FOC_TIMING_END();
  OverrunFlag = false;
 
 // ###############################################################################

}
