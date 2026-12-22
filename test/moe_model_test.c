/*
 * B0 / M01: drive the real MX_TIM_Init() against a model of the HAL effects
 * and record every 0 -> 1 transition of the main output enable (MOE).
 *
 * On the original firmware MX_TIM_Init() calls HAL_TIM_PWM_Start() /
 * HAL_TIMEx_PWMN_Start(), and the real HAL sets MOE inside those calls. No
 * local authorization exists at that point, so every front is forbidden.
 *
 * This test is expected to FAIL until the MOE ownership is fixed (B2).
 * The healthy control proves that the detector is not simply always red.
 */
#include <stdio.h>
#include "stm32f1xx_hal.h"

void MX_TIM_Init(void);
void MX_ADC1_Init(void);

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

int main(void) {
  /* --- Defect scenario: the real firmware initialization --------------- */
  model_reset();
  MX_TIM_Init();

  printf("MOE fronts after MX_TIM_Init: %d (forbidden: %d)\n",
         model_moe_fronts(), model_forbidden_moe_fronts());
  expect(model_forbidden_moe_fronts() == 0,
         "MX_TIM_Init must not raise MOE before an explicit local authorization");
  expect((TIM1->CR1 & TIM_CR1_CEN) != 0 && (TIM8->CR1 & TIM_CR1_CEN) != 0,
         "both counters run after MX_TIM_Init");
  expect((TIM1->BDTR & TIM_BDTR_MOE) == 0 && (TIM8->BDTR & TIM_BDTR_MOE) == 0,
         "both MOE bits stay zero after MX_TIM_Init");

  /* M01: DMA stays live while MOE stays off. */
  MX_ADC1_Init();
  expect((DMA1_Channel1->CCR & DMA_CCR_EN) != 0, "ADC DMA is enabled");
  expect(DMA1_Channel1->CNDTR == 5, "ADC DMA transfers five words");
  expect((TIM1->BDTR & TIM_BDTR_MOE) == 0 && (TIM8->BDTR & TIM_BDTR_MOE) == 0,
         "ADC/DMA setup does not raise MOE");

  /* --- Healthy control: no start, then one authorized start ----------- */
  model_reset();
  TIM_HandleTypeDef htim;
  TIM_OC_InitTypeDef oc;
  TIM_BreakDeadTimeConfigTypeDef bdtr;

  htim.Instance = TIM1;
  htim.Init.Prescaler = 0;
  htim.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim.Init.Period = 2000;
  htim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim.Init.RepetitionCounter = 0;
  htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  oc.OCMode = TIM_OCMODE_PWM1;
  oc.Pulse = 0;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCNPolarity = TIM_OCNPOLARITY_LOW;
  oc.OCFastMode = TIM_OCFAST_DISABLE;
  oc.OCIdleState = TIM_OCIDLESTATE_RESET;
  oc.OCNIdleState = TIM_OCNIDLESTATE_SET;
  bdtr.OffStateRunMode = TIM_OSSR_ENABLE;
  bdtr.OffStateIDLEMode = TIM_OSSI_ENABLE;
  bdtr.LockLevel = TIM_LOCKLEVEL_OFF;
  bdtr.DeadTime = 48;
  bdtr.BreakState = TIM_BREAK_DISABLE;
  bdtr.BreakPolarity = TIM_BREAKPOLARITY_LOW;
  bdtr.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;

  expect(HAL_TIM_PWM_Init(&htim) == HAL_OK, "control: timer init");
  expect(HAL_TIM_PWM_ConfigChannel(&htim, &oc, TIM_CHANNEL_1) == HAL_OK, "control: channel config");
  expect(HAL_TIMEx_ConfigBreakDeadTime(&htim, &bdtr) == HAL_OK, "control: break/dead-time config");
  expect(model_moe_fronts() == 0, "control: configuration alone raises no MOE");

  model_authorize_outputs(1);
  expect(HAL_TIM_PWM_Start(&htim, TIM_CHANNEL_1) == HAL_OK, "control: authorized start");
  expect(model_moe_fronts() == 1, "control: exactly one MOE front");
  expect(model_last_front_authorized() == 1, "control: the front follows the authorization");
  expect((htim.Instance->CR1 & TIM_CR1_CEN) != 0, "control: counter is running");

  printf(failures ? "MOE model: %d failure(s)\n" : "MOE model: all tests passed\n", failures);
  return failures ? 1 : 0;
}
