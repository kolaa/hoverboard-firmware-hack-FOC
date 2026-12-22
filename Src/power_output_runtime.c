#include "stm32f1xx_hal.h"
#include "defines.h"
#include "power_output.h"
#include "power_output_runtime.h"
#include "board_safety.h"
#include "timer_flags.h"

/* Commands owned by the FOC module. */
extern volatile int pwml;
extern volatile int pwmr;
extern uint8_t enable;

static power_output_t g;
static uint32_t maxMoeOnGapCycles;
static uint32_t maxMoeOffGapCycles;
static uint8_t terminalMoeFault;

static int hardware_fault_present(void);

#ifdef POWER_OUTPUT_TEST_HOOKS
static int clearFailRemaining;
static int aoeStuckRemaining;
void PowerOutput_TestInjectClearFail(int n) { clearFailRemaining = n; }
void PowerOutput_TestInjectAoeStuck(int n) { aoeStuckRemaining = n; }
#endif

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
    if (gap > maxMoeOnGapCycles) maxMoeOnGapCycles = gap;
    return ((RIGHT_TIM->BDTR & TIM_BDTR_MOE) != 0) && ((LEFT_TIM->BDTR & TIM_BDTR_MOE) != 0);
  }
#ifdef POWER_OUTPUT_TEST_HOOKS
  if (clearFailRemaining > 0) { clearFailRemaining--; return 0; }
#endif
  RIGHT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  uint32_t t0 = DWT->CYCCNT;
  LEFT_TIM->BDTR  &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  uint32_t gap = DWT->CYCCNT - t0;
  if (gap > maxMoeOffGapCycles) maxMoeOffGapCycles = gap;
  /* The readback covers both MOE and AOE on both timers. The test hook only
   * reports a stuck AOE bit; it never writes the register. */
  int aoe = ((RIGHT_TIM->BDTR | LEFT_TIM->BDTR) & TIM_BDTR_AOE) != 0;
#ifdef POWER_OUTPUT_TEST_HOOKS
  if (aoeStuckRemaining > 0) { aoeStuckRemaining--; aoe = 1; }
#endif
  return !aoe &&
         ((RIGHT_TIM->BDTR & TIM_BDTR_MOE) == 0) &&
         ((LEFT_TIM->BDTR  & TIM_BDTR_MOE) == 0);
}

/* Clear both bridges; if the readback refuses, escalate to disconnecting the
 * outputs and stopping the counters. A persistent failure is terminal. */
static int moe_force_off(void) {
  if (moe_write_both(0)) return 1;
  for (int i = 0; i < 2; i++) {
    if (moe_write_both(0)) return 1;
  }
  RIGHT_TIM->CCER = 0;
  LEFT_TIM->CCER = 0;
  RIGHT_TIM->CR1 &= ~TIM_CR1_CEN;
  LEFT_TIM->CR1 &= ~TIM_CR1_CEN;
  RIGHT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  LEFT_TIM->BDTR &= ~(TIM_BDTR_MOE | TIM_BDTR_AOE);
  if (moe_write_both(0)) return 1;
  terminalMoeFault = 1;
  board_safety_latch(BOARD_DIAG_OUTPUT_INHIBIT);
  return 0;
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
  maxMoeOnGapCycles = 0;
  maxMoeOffGapCycles = 0;
  terminalMoeFault = 0;
  uint32_t primask = primask_save();
  (void)moe_force_off();
  primask_restore(primask);
}

void PowerOutput_SetArmGeneration(uint32_t gen) {
  uint32_t primask = primask_save();
  uint32_t revokesBefore = g.revokes;
  power_output_set_arm_generation(&g, gen);
  /* A new intent superseded the pending/armed request: drop MOE in the same
   * critical section instead of leaving it on for up to one PWM period. */
  if (g.revokes != revokesBefore) (void)moe_force_off();
  primask_restore(primask);
}

void PowerOutput_Request(void) {
  if (board_safety_outputs_inhibited() || terminalMoeFault) return;
  uint32_t primask = primask_save();
  (void)power_output_request(&g);
  primask_restore(primask);
}

void PowerOutput_Revoke(void) {
  uint32_t primask = primask_save();
  power_output_revoke(&g);
  (void)moe_force_off();
  write_zero_ccrs();
  pwml = 0;
  pwmr = 0;
  primask_restore(primask);
}

void PowerOutput_Inhibit(void) {
  uint32_t primask = primask_save();
  power_output_revoke(&g);
  (void)moe_force_off();
  primask_restore(primask);
}

/* Current-limit path: classify the clear before the owner sees it. The AOE and
 * break checks must run before the clear, because clearing MOE also clears AOE
 * and would hide a hardware fault. */
void PowerOutput_Chop(void) {
  uint32_t primask = primask_save();
  int rightOn = (RIGHT_TIM->BDTR & TIM_BDTR_MOE) != 0;
  int leftOn  = (LEFT_TIM->BDTR  & TIM_BDTR_MOE) != 0;
  int aoe     = ((RIGHT_TIM->BDTR | LEFT_TIM->BDTR) & TIM_BDTR_AOE) != 0;
  int hwBreak = ((RIGHT_TIM->SR | LEFT_TIM->SR) & TIM_SR_BIF) != 0;
  int armed   = power_output_is_armed(&g);
  power_off_cause_t cause = power_output_off_cause(&g);
  int chopping = (cause == POWER_OFF_CAUSE_CURRENT_LIMIT);
  int expectedOn = armed && !chopping;
  int moeMatches = expectedOn ? (rightOn && leftOn) : (!rightOn && !leftOn);
  int permissionCurrent = g.armBound && (g.armGeneration > g.revokedThrough);
  int hardwareCause = (cause == POWER_OFF_CAUSE_HARDWARE_FAULT ||
                       cause == POWER_OFF_CAUSE_UNEXPECTED);

  if (hardware_fault_present() || aoe || hwBreak || hardwareCause ||
      (armed && (!moeMatches || !permissionCurrent))) {
    power_off_cause_t c = (aoe || hwBreak || cause == POWER_OFF_CAUSE_HARDWARE_FAULT)
                          ? POWER_OFF_CAUSE_HARDWARE_FAULT : POWER_OFF_CAUSE_UNEXPECTED;
    power_output_note_unexpected(&g, c);
    (void)moe_force_off();
    primask_restore(primask);
    return;
  }

  if (!armed) {
    /* Nothing enabled: only make sure the bridges are off, never classify. */
    if (!moe_write_both(0)) {
      power_output_note_unexpected(&g, POWER_OFF_CAUSE_HARDWARE_FAULT);
      (void)moe_force_off();
    }
    primask_restore(primask);
    return;
  }

  power_output_note_current_limit(&g);
  if (!moe_write_both(0)) {
    /* First failed readback: emergency shutdown, never keep the permission. */
    power_output_note_unexpected(&g, POWER_OFF_CAUSE_HARDWARE_FAULT);
    (void)moe_force_off();
  }
  primask_restore(primask);
}

void PowerOutput_KeepOff(void) {
  uint32_t primask = primask_save();
  (void)moe_force_off();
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
  if (g.generation != 0xFFFFFFFFu) g.generation++;   /* invalidate decisions */
  if (g.armGeneration > g.revokedThrough) g.revokedThrough = g.armGeneration;
  g.state = POWER_OUTPUT_IDLE;
  g.armBound = 0;
  g.chopping = 0;
  g.prepared = 0;
  g.offCause = POWER_OFF_CAUSE_HARDWARE_FAULT;
}

int PowerOutput_Armed(void) { return power_output_is_armed(&g); }
power_off_cause_t PowerOutput_OffCause(void) { return power_output_off_cause(&g); }
uint32_t PowerOutput_Generation(void) { return g.generation; }
uint32_t PowerOutput_MaxMoeGapCycles(void) { return maxMoeOnGapCycles; }
uint32_t PowerOutput_MaxMoeOffGapCycles(void) { return maxMoeOffGapCycles; }

/* One place for every hardware fault source: AOE, break flag, terminal MOE
 * failure and the B1 hardware latch. */
static int hardware_fault_present(void) {
  if (((RIGHT_TIM->BDTR | LEFT_TIM->BDTR) & TIM_BDTR_AOE) != 0) return 1;
  if (((RIGHT_TIM->SR | LEFT_TIM->SR) & TIM_SR_BIF) != 0) return 1;
  if (terminalMoeFault) return 1;
  if (board_safety_outputs_inhibited()) return 1;
  return 0;
}

void PowerOutput_FocStep(const power_output_inputs_t *in) {
  /* AOE/BIF must never be present: nobody may hand the bridges back to the
   * timer automatically, and a break event is a hardware fault. */
  if (hardware_fault_present()) {
    power_output_note_unexpected(&g, POWER_OFF_CAUSE_HARDWARE_FAULT);
    (void)moe_force_off();
    return;
  }

  /* An MOE loss while ARMED is only expected after a current-limit chop.
   * Anything else may be a hardware protective trip: latch and never resume. */
  int rightOn = (RIGHT_TIM->BDTR & TIM_BDTR_MOE) != 0;
  int leftOn  = (LEFT_TIM->BDTR  & TIM_BDTR_MOE) != 0;
  if (g.state == POWER_OUTPUT_ARMED && (!rightOn || !leftOn) &&
      power_output_off_cause(&g) != POWER_OFF_CAUSE_CURRENT_LIMIT) {
    int hwBreak = ((RIGHT_TIM->SR | LEFT_TIM->SR) & TIM_SR_BIF) ? 1 : 0;
    power_output_note_unexpected(&g, hwBreak ? POWER_OFF_CAUSE_HARDWARE_FAULT
                                            : POWER_OFF_CAUSE_UNEXPECTED);
    (void)moe_force_off();
    return;
  }

  uint8_t rightUpdate = 0, leftUpdate = 0;
  if (RIGHT_TIM->SR & TIM_SR_UIF) { rightUpdate = 1; TimerFlags_ClearUif(RIGHT_TIM); }
  if (LEFT_TIM->SR  & TIM_SR_UIF) { leftUpdate  = 1; TimerFlags_ClearUif(LEFT_TIM); }

  uint32_t gen = g.generation;
  power_output_action_t action = power_output_step(&g, in, gen, rightUpdate, leftUpdate);

  if (board_safety_outputs_inhibited()) {
    uint32_t primask = primask_save();
    power_output_revoke(&g);
    (void)moe_force_off();
    write_zero_ccrs();
    primask_restore(primask);
    return;
  }

  switch (action) {
    case POWER_OUTPUT_INHIBIT: {
      uint32_t primask = primask_save();
      (void)moe_force_off();
      if (g.state == POWER_OUTPUT_IDLE) write_zero_ccrs();
      primask_restore(primask);
      break;
    }
    case POWER_OUTPUT_PREPARE: {
      pwml = 0;
      pwmr = 0;
      write_safe_ccrs();
      /* Drop any update event that happened before or during the safe write:
       * only a UEV strictly after this point may confirm the CCR set. */
      TimerFlags_ClearUif(RIGHT_TIM);
      TimerFlags_ClearUif(LEFT_TIM);
      uint32_t primask = primask_save();
      (void)moe_force_off();
      primask_restore(primask);
      break;
    }
    case POWER_OUTPUT_CONFIRM: {
      uint32_t primask = primask_save();
      int ok = power_output_generation_is_current(&g, gen) &&
               g.state == POWER_OUTPUT_PREPARING &&
               g.sawRightUpdate && g.sawLeftUpdate &&
               !board_safety_outputs_inhibited() &&
               !hardware_fault_present();
      if (ok) {
        pwml = 0;
        pwmr = 0;
        write_safe_ccrs();
        int wrote = moe_write_both(1);
        if (wrote && power_output_moe_readback_ok(1,
                (RIGHT_TIM->BDTR & TIM_BDTR_MOE) != 0,
                (LEFT_TIM->BDTR & TIM_BDTR_MOE) != 0) &&
            power_output_generation_is_current(&g, gen)) {
          power_output_mark_armed(&g, gen);
        } else {
          (void)moe_force_off();
          power_output_revoke(&g);
        }
      } else {
        (void)moe_force_off();
      }
      primask_restore(primask);
      break;
    }
    case POWER_OUTPUT_HOLD: {
      /* After a current-limit chop the predicate has been rechecked; the
       * owner may restore MOE for the same generation. Never for a stale one. */
      if (!rightOn || !leftOn) {
        uint32_t primask = primask_save();
        if (power_output_generation_is_current(&g, gen) &&
            power_output_off_cause(&g) == POWER_OFF_CAUSE_CURRENT_LIMIT &&
            !board_safety_outputs_inhibited() &&
            !hardware_fault_present()) {
          int ok = moe_write_both(1);
          if (ok && power_output_moe_readback_ok(1,
                  (RIGHT_TIM->BDTR & TIM_BDTR_MOE) != 0,
                  (LEFT_TIM->BDTR & TIM_BDTR_MOE) != 0)) {
            power_output_note_restored(&g);
          } else {
            (void)moe_force_off();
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
