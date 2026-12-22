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
  TIM1->SR |= TIM_SR_UIF;
  TIM8->SR |= TIM_SR_UIF;
}

static int moe_both(void) {
  return ((TIM1->BDTR & TIM_BDTR_MOE) != 0) && ((TIM8->BDTR & TIM_BDTR_MOE) != 0);
}

static int moe_none(void) {
  return ((TIM1->BDTR & TIM_BDTR_MOE) == 0) && ((TIM8->BDTR & TIM_BDTR_MOE) == 0);
}

int main(void) {
  board_safety_init();

  if (board_safety_image_is_diagnostic()) {
    expect(board_safety_authorize_startup() == 0, "diagnostic image cannot authorize");
    model_reset();
    TIM1->ARR = TIM8->ARR = 2000;
    PowerOutput_Init();
    power_output_inputs_t in = valid_inputs();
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

  /* M05: current chopping clears both, first good frame stays off, second
   * restores for the same ARM (no new enable). */
  in.leftCurrent = 500;
  PowerOutput_FocStep(&in);
  expect(moe_none(), "M05: overcurrent clears both MOE bits");
  in.leftCurrent = 10;
  PowerOutput_FocStep(&in);
  expect(moe_none(), "M05: first good frame stays inhibited");
  PowerOutput_FocStep(&in);
  expect(moe_both(), "M05: second good frame restores MOE");
  expect(PowerOutput_Armed(), "M05: still the same ARM");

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
  expect(board_startup_power_verify() == 1, "M06: supply recovered");
  in.powerOk = (uint8_t)board_startup_power_is_ok();
  expect(in.powerOk == 1, "M06: power latch follows the readback");

  /* NMI/fault terminal path invalidates the permission and leaves no ARM. */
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

  /* M04: revoke invalidates the pending decision. */
  PowerOutput_Revoke();
  expect(moe_none(), "M04: revoke clears both MOE bits");
  uint32_t oldGen = PowerOutput_Generation();
  PowerOutput_Request();
  both_updates();
  PowerOutput_FocStep(&in);        /* PREPARE */
  PowerOutput_Revoke();
  both_updates();
  PowerOutput_FocStep(&in);        /* old decision must not raise MOE */
  expect(moe_none(), "M04: stale decision cannot return MOE after revoke");
  expect(PowerOutput_Generation() != oldGen, "M04: revoke changed the generation");
  expect(!PowerOutput_Armed(), "M04: never armed");

  printf(failures ? "moe_owner_hw: %d failure(s)\n" : "moe_owner_hw: all tests passed\n", failures);
  return failures ? 1 : 0;
}
