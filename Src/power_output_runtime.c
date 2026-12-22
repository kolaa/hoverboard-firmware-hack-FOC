#include "stm32f1xx_hal.h"
#include "defines.h"
#include "power_output.h"
#include "power_output_runtime.h"
#include "board_safety.h"

/* Commands owned by the FOC module. */
extern volatile int pwml;
extern volatile int pwmr;
extern uint8_t enable;

static power_output_t g;
static uint32_t maxMoeGapCycles;

static uint32_t primask_save(void) {
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void primask_restore(uint32_t primask) {
  if (!primask) __enable_irq();
}

/* Two writes, measured. Returns 1 only if the requested state is read back. */
static int moe_write_both(int on) {
  if (on) {
    RIGHT_TIM->BDTR |= TIM_BDTR_MOE;
    uint32_t t0 = DWT->CYCCNT;
    LEFT_TIM->BDTR  |= TIM_BDTR_MOE;
    uint32_t t1 = DWT->CYCCNT;
    uint32_t gap = t1 - t0;
    if (gap > maxMoeGapCycles) maxMoeGapCycles = gap;
    return ((RIGHT_TIM->BDTR & TIM_BDTR_MOE) != 0) && ((LEFT_TIM->BDTR & TIM_BDTR_MOE) != 0);
  }
  RIGHT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  LEFT_TIM->BDTR  &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  return ((RIGHT_TIM->BDTR & TIM_BDTR_MOE) == 0) && ((LEFT_TIM->BDTR & TIM_BDTR_MOE) == 0);
}

static void write_safe_ccrs(void) {
  uint16_t mid = (uint16_t)(RIGHT_TIM->ARR / 2u);
  RIGHT_TIM->CCR1 = RIGHT_TIM->CCR2 = RIGHT_TIM->CCR3 = mid;
  LEFT_TIM->CCR1  = LEFT_TIM->CCR2  = LEFT_TIM->CCR3  = mid;
}

static void write_zero_ccrs(void) {
  RIGHT_TIM->CCR1 = RIGHT_TIM->CCR2 = RIGHT_TIM->CCR3 = 0;
  LEFT_TIM->CCR1  = LEFT_TIM->CCR2  = LEFT_TIM->CCR3  = 0;
}

void PowerOutput_Init(void) {
  power_output_init(&g);
  maxMoeGapCycles = 0;
  uint32_t primask = primask_save();
  moe_write_both(0);
  primask_restore(primask);
}

void PowerOutput_Request(void) {
  if (board_safety_outputs_inhibited()) return;
  power_output_request(&g);
}

void PowerOutput_Revoke(void) {
  uint32_t primask = primask_save();
  power_output_revoke(&g);
  moe_write_both(0);
  write_zero_ccrs();
  pwml = 0;
  pwmr = 0;
  primask_restore(primask);
}

void PowerOutput_Inhibit(void) {
  uint32_t primask = primask_save();
  power_output_revoke(&g);
  moe_write_both(0);
  primask_restore(primask);
}

void PowerOutput_KeepOff(void) {
  uint32_t primask = primask_save();
  moe_write_both(0);
  primask_restore(primask);
}

/* Terminal fault path (NMI/HardFault). It never returns to the interrupted
 * write and does not rely on PRIMASK or on a consistent state machine. */
void PowerOutput_FaultTerminal(void) {
  RIGHT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  LEFT_TIM->BDTR  &= ~TIM_BDTR_MOE;
  LEFT_TIM->BDTR  &= ~TIM_BDTR_AOE;
  RIGHT_TIM->CCR1 = RIGHT_TIM->CCR2 = RIGHT_TIM->CCR3 = RIGHT_TIM->CCR4 = 0;
  LEFT_TIM->CCR1  = LEFT_TIM->CCR2  = LEFT_TIM->CCR3  = LEFT_TIM->CCR4  = 0;
  pwml = 0;
  pwmr = 0;
  g.generation++;          /* invalidate every outstanding decision */
  g.state = POWER_OUTPUT_IDLE;
  g.chopping = 0;
  g.prepared = 0;
}

int PowerOutput_Armed(void) { return power_output_is_armed(&g); }
uint32_t PowerOutput_Generation(void) { return g.generation; }
uint32_t PowerOutput_MaxMoeGapCycles(void) { return maxMoeGapCycles; }

void PowerOutput_FocStep(const power_output_inputs_t *in) {
  uint8_t rightUpdate = 0, leftUpdate = 0;
  if (RIGHT_TIM->SR & TIM_SR_UIF) { rightUpdate = 1; RIGHT_TIM->SR = (uint16_t)~TIM_SR_UIF; }
  if (LEFT_TIM->SR  & TIM_SR_UIF) { leftUpdate  = 1; LEFT_TIM->SR  = (uint16_t)~TIM_SR_UIF; }

  uint32_t gen = g.generation;
  power_output_action_t action = power_output_step(&g, in, gen, rightUpdate, leftUpdate);

  if (board_safety_outputs_inhibited()) {
    uint32_t primask = primask_save();
    power_output_revoke(&g);
    moe_write_both(0);
    write_zero_ccrs();
    primask_restore(primask);
    return;
  }

  switch (action) {
    case POWER_OUTPUT_INHIBIT: {
      uint32_t primask = primask_save();
      moe_write_both(0);
      if (g.state == POWER_OUTPUT_IDLE) write_zero_ccrs();
      primask_restore(primask);
      break;
    }
    case POWER_OUTPUT_PREPARE: {
      pwml = 0;
      pwmr = 0;
      write_safe_ccrs();
      uint32_t primask = primask_save();
      moe_write_both(0);
      primask_restore(primask);
      break;
    }
    case POWER_OUTPUT_CONFIRM: {
      uint32_t primask = primask_save();
      int ok = power_output_generation_is_current(&g, gen) &&
               g.state == POWER_OUTPUT_PREPARING &&
               g.sawRightUpdate && g.sawLeftUpdate &&
               !board_safety_outputs_inhibited();
      if (ok) {
        pwml = 0;
        pwmr = 0;
        write_safe_ccrs();
        if (moe_write_both(1) && power_output_generation_is_current(&g, gen)) {
          power_output_mark_armed(&g, gen);
        } else {
          moe_write_both(0);
          power_output_revoke(&g);
        }
      } else {
        moe_write_both(0);
      }
      primask_restore(primask);
      break;
    }
    case POWER_OUTPUT_HOLD: {
      /* After a current-limit chop the predicate has been rechecked; the
       * owner may restore MOE for the same generation. Never for a stale one. */
      if (((RIGHT_TIM->BDTR & TIM_BDTR_MOE) == 0) || ((LEFT_TIM->BDTR & TIM_BDTR_MOE) == 0)) {
        uint32_t primask = primask_save();
        if (power_output_generation_is_current(&g, gen) &&
            !board_safety_outputs_inhibited()) {
          int ok = moe_write_both(1);
          if (!ok || !power_output_moe_readback_ok(1,
                  (RIGHT_TIM->BDTR & TIM_BDTR_MOE) != 0,
                  (LEFT_TIM->BDTR & TIM_BDTR_MOE) != 0)) {
            moe_write_both(0);
            power_output_revoke(&g);
          }
        }
        primask_restore(primask);
      }
      break;
    }
    default:
      break;
  }
}
