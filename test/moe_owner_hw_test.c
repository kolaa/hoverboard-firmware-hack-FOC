/*
 * B2 / M03-M05: hardware side of the MOE owner against the host HAL model.
 * Checks the first-enable CCR preparation, the boundary confirmation, the
 * revoke race and the current-limit re-enable rule.
 */
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "board_safety.h"
#include "board_startup.h"
#include "power_output.h"
#include "power_output_runtime.h"
#include "timer_flags.h"

volatile int pwml;
volatile int pwmr;
uint8_t enable;

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static power_output_inputs_t valid_inputs(void) {
  power_output_inputs_t in;
  memset(&in, 0, sizeof(in));
  in.armValid = 1;
  in.neutralFresh = 1;
  in.inputsValid = 1;
  in.noFault = 1;
  in.powerOk = 1;
  in.adcFresh = 1;
  in.calibrationDone = 1;
  in.deadlineOk = 1;
  in.leftCurrent = 10;
  in.rightCurrent = 10;
  in.currentLimit = 100;
  return in;
}

static void both_updates(void) {
  /* Real update event: preloaded CCRs become active and UIF is set. Do not
   * zero SR here: that would destroy a previously raised break flag. */
  model_timer_update_event(TIM1);
  model_timer_update_event(TIM8);
}

static int moe_both(void) {
  return ((TIM1->BDTR & TIM_BDTR_MOE) != 0) && ((TIM8->BDTR & TIM_BDTR_MOE) != 0);
}

static int moe_none(void) {
  return ((TIM1->BDTR & TIM_BDTR_MOE) == 0) && ((TIM8->BDTR & TIM_BDTR_MOE) == 0);
}

static void arm_with(uint32_t gen, const power_output_inputs_t *in) {
  PowerOutput_SetArmGeneration(gen);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(in);
  both_updates();
  PowerOutput_FocStep(in);
}

int main(void) {
  board_safety_init();

  if (board_safety_image_is_diagnostic()) {
    expect(board_safety_authorize_startup() == 0, "diagnostic image cannot authorize");
    model_reset();
    TIM1->ARR = TIM8->ARR = 2000;
    PowerOutput_Init();
    power_output_inputs_t in = valid_inputs();
    PowerOutput_SetArmGeneration(1);
    PowerOutput_Request();
    both_updates();
    PowerOutput_FocStep(&in);
    both_updates();
    PowerOutput_FocStep(&in);
    expect(moe_none(), "diagnostic image never raises MOE");
    expect(!PowerOutput_Armed(), "diagnostic image never reports ARMED");
    printf(failures ? "moe_owner_hw: %d failure(s)\n" : "moe_owner_hw: all tests passed\n", failures);
    return failures ? 1 : 0;
  }

  expect(board_safety_authorize_startup() == 1, "normal image authorizes after clean startup");
  model_reset();
  TIM1->ARR = TIM8->ARR = 2000;
  PowerOutput_Init();
  power_output_inputs_t in = valid_inputs();

  /* Old CCRs hold arbitrary nonzero values. */
  TIM1->CCR1 = 11; TIM1->CCR2 = 22; TIM1->CCR3 = 33;
  TIM8->CCR1 = 44; TIM8->CCR2 = 55; TIM8->CCR3 = 66;
  pwml = 500; pwmr = -500;

  PowerOutput_SetArmGeneration(1);
  uint32_t gen = (PowerOutput_Request(), PowerOutput_Generation());
  (void)gen;
  both_updates();
  PowerOutput_FocStep(&in);
  expect(moe_none(), "M03: no MOE on the preparation pass");
  expect(pwml == 0 && pwmr == 0, "M03: command chain zeroed before enable");
  expect(TIM1->CCR1 == 1000 && TIM1->CCR2 == 1000 && TIM1->CCR3 == 1000 &&
         TIM8->CCR1 == 1000 && TIM8->CCR2 == 1000 && TIM8->CCR3 == 1000,
         "M03: old CCRs replaced by the consistent safe value");
  expect(!PowerOutput_Armed(), "M03: not ARMED before the boundary confirmation");

  both_updates();
  PowerOutput_FocStep(&in);
  expect(moe_both(), "M03: MOE raised only after both boundaries");
  expect(PowerOutput_Armed(), "M03: ARMED confirmed to the caller");
  expect(TIM1->CCR1_active == 1000 && TIM1->CCR2_active == 1000 && TIM1->CCR3_active == 1000 &&
         TIM8->CCR1_active == 1000 && TIM8->CCR2_active == 1000 && TIM8->CCR3_active == 1000,
         "M03: the safe CCR set is active before MOE");

  /* UEV position relative to the safe CCR write: an update that happened
   * before the write must never be taken as confirmation. */
  for (int delay = 0; delay < 3; delay++) {
    in = valid_inputs();
    PowerOutput_Init();
    PowerOutput_SetArmGeneration(50 + (uint32_t)delay);
    PowerOutput_Request();
    for (int i = 0; i < delay; i++) both_updates();   /* before the write */
    PowerOutput_FocStep(&in);                          /* PREPARE */
    expect(moe_none() && !PowerOutput_Armed(), "UEV before the write does not confirm");
    both_updates();                                    /* after the write */
    PowerOutput_FocStep(&in);                          /* CONFIRM */
    expect(PowerOutput_Armed(), "UEV after the write confirms");
  }

  /* M05: current chopping clears both, first good frame stays off, second
   * restores for the same ARM (no new enable). */
  uint32_t genBeforeChop = PowerOutput_Generation();
  in.leftCurrent = 500;
  PowerOutput_FocStep(&in);
  expect(moe_none(), "M05: overcurrent clears both MOE bits");
  in.leftCurrent = 10;
  PowerOutput_FocStep(&in);
  expect(moe_none(), "M05: first good frame stays inhibited");
  PowerOutput_FocStep(&in);
  expect(moe_both(), "M05: second good frame restores MOE");
  expect(PowerOutput_Armed(), "M05: still the same ARM");
  expect(PowerOutput_Generation() == genBeforeChop, "M05: chopping does not change the generation");

  /* M06 power wiring: a real PVD readback feeds the owner. */
  host_pwr.CR = PWR_CR_PVDE | PWR_PVDLEVEL_7;
  host_pwr.CSR = 0;
  expect(board_startup_power_verify() == 1, "M06: supply above the PVD threshold");
  host_pwr.CSR = PWR_FLAG_PVDO;
  expect(board_startup_power_verify() == 0, "M06: supply dip detected at runtime");
  in.powerOk = (uint8_t)board_startup_power_is_ok();
  PowerOutput_FocStep(&in);
  expect(moe_none(), "M06: power dip clears both MOE bits");
  expect(!PowerOutput_Armed(), "M06: power dip revokes the ARM");
  host_pwr.CSR = 0;
  expect(board_startup_power_verify() == 1, "M06: supply is above the threshold again");
  expect(board_startup_power_is_ok() == 0, "M06: a detected dip stays latched until reset");

  /* After a power revoke the same ARM intent cannot re-arm. powerOk is set
   * manually to isolate the generation fence from the sticky supply latch. */
  in.powerOk = 1;
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  both_updates();
  PowerOutput_FocStep(&in);
  expect(!PowerOutput_Armed(), "power dip: same ARM intent cannot re-arm");

  /* B2-03: unexpected MOE loss latches and cannot resume. */
  /* Real chop: the FOC pre-clears MOE for overcurrent, then the owner runs. */
  arm_with(53, &in);
  expect(PowerOutput_Armed(), "chop test armed");
  PowerOutput_Chop();
  expect(moe_none(), "chop pre-clear drops both MOE bits");
  in.leftCurrent = 500;
  PowerOutput_FocStep(&in);
  expect(PowerOutput_Armed(), "a real chop is not reclassified as an unexpected loss");
  in.leftCurrent = 10;
  PowerOutput_FocStep(&in);
  expect(moe_none(), "chop: first good frame stays off");
  PowerOutput_FocStep(&in);
  expect(moe_both(), "ChoppingRestoreAfterRealPreClearedMoe");


  arm_with(53, &in);
  expect(PowerOutput_Armed(), "fault test armed");
  TIM1->SR = 0; TIM8->SR = 0;
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  PowerOutput_FocStep(&in);
  expect(moe_none(), "unexpected right MOE loss clears the other leg");
  expect(!PowerOutput_Armed(), "unexpected loss latches fault");
  expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_UNEXPECTED, "unexpected cause recorded");
  for (int i = 0; i < 3; i++) PowerOutput_FocStep(&in);
  expect(moe_none(), "unexpected loss cannot resume");

  arm_with(54, &in);
  TIM1->SR = 0; TIM8->SR = 0;
  TIM8->BDTR &= ~TIM_BDTR_MOE;
  PowerOutput_FocStep(&in);
  expect(moe_none() && !PowerOutput_Armed(), "unexpected left MOE loss latches");

  arm_with(55, &in);
  TIM1->SR = 0; TIM8->SR = 0;
  TIM1->BDTR &= ~TIM_BDTR_MOE;
  TIM8->BDTR &= ~TIM_BDTR_MOE;
  PowerOutput_FocStep(&in);
  for (int i = 0; i < 3; i++) PowerOutput_FocStep(&in);
  expect(moe_none() && !PowerOutput_Armed(), "unexpected both MOE loss cannot resume");

  arm_with(56, &in);
  expect(PowerOutput_Armed(), "AOE test armed");
  TIM1->BDTR |= TIM_BDTR_AOE;
  PowerOutput_FocStep(&in);
  expect(moe_none() && !PowerOutput_Armed(), "AOE set clears and revokes");
  expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_HARDWARE_FAULT, "AOE cause is a hardware fault");
  TIM1->BDTR &= ~TIM_BDTR_AOE;

  /* NMI/fault terminal path invalidates the permission and leaves no ARM. */
  PowerOutput_SetArmGeneration(60);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  both_updates();
  PowerOutput_FocStep(&in);
  expect(PowerOutput_Armed(), "terminal: armed before the fault");
  uint32_t faultGen = PowerOutput_Generation();
  PowerOutput_FaultTerminal();
  expect(moe_none(), "terminal fault clears both MOE bits");
  expect(!PowerOutput_Armed(), "terminal fault leaves no ARM");
  expect(PowerOutput_Generation() != faultGen, "terminal fault invalidates the generation");
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  both_updates();
  PowerOutput_FocStep(&in);
  expect(!PowerOutput_Armed(), "terminal fault cannot be re-armed with the same intent");

  /* A new intent drops MOE in the same critical section. */
  arm_with(62, &in);
  expect(moe_both(), "new-intent test armed");
  PowerOutput_SetArmGeneration(63);
  expect(moe_none(), "a new intent clears MOE immediately");

  /* M04: revoke invalidates the pending decision. */
  PowerOutput_Revoke();
  expect(moe_none(), "M04: revoke clears both MOE bits");
  uint32_t oldGen = PowerOutput_Generation();
  PowerOutput_SetArmGeneration(64);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);        /* PREPARE */
  PowerOutput_Revoke();
  both_updates();
  PowerOutput_FocStep(&in);        /* old decision must not raise MOE */
  expect(moe_none(), "M04: stale decision cannot return MOE after revoke");
  expect(PowerOutput_Generation() != oldGen, "M04: revoke changed the generation");
  expect(!PowerOutput_Armed(), "M04: never armed");

  /* UEV between the UIF clear and the safe CCR write cannot be attributed to
   * the safe set: the PREPARE pass clears UIF after writing. */
  in = valid_inputs();
  PowerOutput_Init();
  PowerOutput_SetArmGeneration(70);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);        /* PREPARE: writes safe CCRs, clears UIF */
  PowerOutput_FocStep(&in);        /* no new UEV since the write */
  expect(moe_none() && !PowerOutput_Armed(), "stale UEV is not counted after the safe write");
  both_updates();
  PowerOutput_FocStep(&in);
  expect(PowerOutput_Armed(), "fresh UEV after the safe write confirms");
  /* AOE set in the same frame as a chop must latch a hardware fault, not be
   * silently cleared by the chop. */
  arm_with(71, &in);
  TIM1->BDTR |= TIM_BDTR_AOE;
  PowerOutput_Chop();
  expect(moe_none() && !PowerOutput_Armed(), "AOE plus chop clears and revokes");
  expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_HARDWARE_FAULT, "AOE plus chop latches HARDWARE_FAULT");
  TIM1->BDTR &= ~TIM_BDTR_AOE;

  /* B2-13: an unexpected MOE loss in the same frame as a chop must not be
   * classified as a normal current limit and must never recover. */
  for (int side = 0; side < 3; side++) {
    in = valid_inputs();
    arm_with(72 + (uint32_t)side, &in);
    if (side != 1) TIM1->BDTR &= ~TIM_BDTR_MOE;   /* right */
    if (side != 0) TIM8->BDTR &= ~TIM_BDTR_MOE;   /* left */
    in.leftCurrent = 500;
    PowerOutput_Chop();
    PowerOutput_FocStep(&in);
    in.leftCurrent = 10;
    PowerOutput_FocStep(&in);
    PowerOutput_FocStep(&in);
    char msg[80];
    snprintf(msg, sizeof(msg), "unexpected MOE loss plus chop cannot recover (%d)", side);
    expect(moe_none() && !PowerOutput_Armed(), msg);
  }

  /* Hardware break flag and a chop in the same frame. */
  in = valid_inputs();
  arm_with(75, &in);
  TIM1->SR = TIM_SR_BIF;
  in.leftCurrent = 500;
  PowerOutput_Chop();
  expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_HARDWARE_FAULT, "BreakFlagAndChopSameFrame latches HARDWARE_FAULT");
  TIM1->SR = 0;

  /* Repeated legitimate chopping still recovers. */
  in = valid_inputs();
  arm_with(76, &in);
  PowerOutput_Chop();
  PowerOutput_Chop();   /* both MOE already legitimately off */
  expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_CURRENT_LIMIT, "repeated chop keeps CURRENT_LIMIT");
  in.leftCurrent = 10;
  PowerOutput_FocStep(&in);
  PowerOutput_FocStep(&in);
  expect(moe_both(), "RepeatedLegitimateChopStillRecovers");

  /* B2-17: a break flag must block MOE everywhere, not only on an ARMED loss. */
  in = valid_inputs();
  PowerOutput_Init();
  PowerOutput_SetArmGeneration(100);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);                 /* PREPARE */
  TIM1->SR |= TIM_SR_BIF;
  both_updates();
  PowerOutput_FocStep(&in);
  expect(moe_none() && !PowerOutput_Armed() &&
         PowerOutput_OffCause() == POWER_OFF_CAUSE_HARDWARE_FAULT, "BifBeforeConfirmRight");
  TIM1->SR = 0;

  PowerOutput_Init();
  PowerOutput_SetArmGeneration(101);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  TIM8->SR |= TIM_SR_BIF;
  both_updates();
  PowerOutput_FocStep(&in);
  expect(moe_none() && !PowerOutput_Armed(), "BifBeforeConfirmLeft");
  TIM8->SR = 0;

  /* BIF before the first and before the second good frame after a chop. */
  arm_with(102, &in);
  PowerOutput_Chop();
  TIM1->SR |= TIM_SR_BIF;
  PowerOutput_FocStep(&in);
  expect(moe_none() && !PowerOutput_Armed(), "BifAfterChopBeforeFirstGoodFrame");
  TIM1->SR = 0;

  arm_with(103, &in);
  PowerOutput_Chop();
  PowerOutput_FocStep(&in);                 /* first good frame */
  TIM8->SR |= TIM_SR_BIF;
  PowerOutput_FocStep(&in);                 /* would be the second */
  expect(moe_none() && !PowerOutput_Armed(), "BifAfterChopBeforeSecondGoodFrame");
  TIM8->SR = 0;

  arm_with(104, &in);
  PowerOutput_Chop();
  TIM1->SR |= TIM_SR_BIF;
  PowerOutput_Chop();
  expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_HARDWARE_FAULT, "BifDuringRepeatedChop");
  TIM1->SR = 0;

  /* BIF survives an ordinary update event and blocks a new intent. */
  TIM1->SR |= TIM_SR_BIF;
  model_timer_update_event(TIM1);
  expect((TIM1->SR & TIM_SR_BIF) != 0, "BifPersistsAcrossUpdateEvent");

  PowerOutput_Init();
  PowerOutput_SetArmGeneration(105);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  PowerOutput_SetArmGeneration(106);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  both_updates();
  PowerOutput_FocStep(&in);
  expect(moe_none() && !PowerOutput_Armed(), "NewIntentCannotEnableWithPendingBif");

  TIM1->SR = 0;
  PowerOutput_SetArmGeneration(107);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  both_updates();
  PowerOutput_FocStep(&in);
  expect(PowerOutput_Armed(), "a cleared break flag allows a new intent");

  /* B2-18: clearing UIF preserves the break flag (rc_w0 semantics). */
  TIM1->SR = TIM_SR_BIF | TIM_SR_UIF;
  TimerFlags_ClearUif(TIM1);
  expect((TIM1->SR & TIM_SR_BIF) != 0 && (TIM1->SR & TIM_SR_UIF) == 0,
         "ClearUifPreservesBreakFlag");
  TIM1->SR = 0;

#ifdef POWER_OUTPUT_TEST_HOOKS
  /* B2-11: a persistent MOE clear readback failure is terminal. */
  board_safety_init();
  board_safety_authorize_startup();
  PowerOutput_Init();
  PowerOutput_SetArmGeneration(80);
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  both_updates();
  PowerOutput_FocStep(&in);
  expect(PowerOutput_Armed(), "clear-fail test armed");
  PowerOutput_TestInjectClearFail(100);
  PowerOutput_Inhibit();
  expect(board_safety_outputs_inhibited() == 1, "persistent clear failure latches the board safety");
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);
  expect(!PowerOutput_Armed(), "terminal clear failure cannot be re-armed");
  PowerOutput_TestInjectClearFail(0);

  /* B2-14: one or two failed clear readbacks during a chop revoke. */
  for (int fails = 1; fails <= 2; fails++) {
    board_safety_init();
    board_safety_authorize_startup();
    model_reset();
    TIM1->ARR = TIM8->ARR = 2000;
    PowerOutput_Init();
    in = valid_inputs();
    arm_with(90 + (uint32_t)fails * 2, &in);
    expect(PowerOutput_Armed(), "chop readback test armed");
    PowerOutput_TestInjectClearFail(fails);
    PowerOutput_Chop();
    expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_HARDWARE_FAULT,
           "chop clear readback failure latches HARDWARE_FAULT");
    expect(!PowerOutput_Armed(), "chop clear readback failure revokes");
    in.leftCurrent = 10;
    PowerOutput_FocStep(&in);
    PowerOutput_FocStep(&in);
    expect(moe_none(), "no recovery through chopping after a clear failure");
  }

  /* B2-14: an AOE clear readback failure is also a hardware fault. */
  board_safety_init();
  board_safety_authorize_startup();
  model_reset();
  TIM1->ARR = TIM8->ARR = 2000;
  PowerOutput_Init();
  in = valid_inputs();
  arm_with(96, &in);
  PowerOutput_TestInjectAoeStuck(1);
  PowerOutput_Chop();
  expect(PowerOutput_OffCause() == POWER_OFF_CAUSE_HARDWARE_FAULT &&
         !PowerOutput_Armed(), "ChopAoeClearReadbackFailure");
  PowerOutput_TestInjectAoeStuck(0);
#endif

  printf(failures ? "moe_owner_hw: %d failure(s)\n" : "moe_owner_hw: all tests passed\n", failures);
  return failures ? 1 : 0;
}
