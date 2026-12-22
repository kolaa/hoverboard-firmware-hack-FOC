/*
 * B2-10: the bridge pins may only switch to their alternate function after the
 * timer protective fields are configured and with MOE=0.
 */
#include <stdio.h>
#include "stm32f1xx_hal.h"
#include "board_startup.h"
#include "setup.h"

uint8_t enable;   /* referenced by the diagnostic path of board_startup.c */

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
  model_reset();
  board_startup_early_inhibit();       /* GPIO outputs, MOE=0 */
  int afterEarly = model_gpio_init_count();
  expect(afterEarly == 13, "early inhibit programs 12 bridge pins and the LED");

  MX_TIM_Init();                       /* timer fields, still MOE=0 */
  expect((TIM1->BDTR & TIM_BDTR_MOE) == 0 && (TIM8->BDTR & TIM_BDTR_MOE) == 0,
         "MOE stays 0 after timer setup");

  MX_BridgeGPIO_AF_Init();             /* now connect the alternate functions */
  int afterAf = model_gpio_init_count();
  expect(afterAf == afterEarly + 12, "12 bridge pins are switched to AF afterwards");

  int zero = 0, moeHigh = 0;
  for (int i = afterEarly; i < afterAf; i++) {
    uint32_t pin = 0;
    if (model_gpio_init_entry(i, NULL, &pin, NULL, NULL) && pin == 0) zero++;
    if (model_gpio_init_moe(i) != 0) moeHigh++;
  }
  expect(zero == 0, "no AF init uses a zero mask");
  expect(moeHigh == 0, "no AF init happens while MOE is set");

  int allPins = 1;
  uint32_t count = board_startup_bridge_pin_count();
  for (uint32_t i = 0; i < count; i++) {
    uint8_t port; uint16_t pin; uint32_t safe; int low;
    if (!board_startup_bridge_pin(i, &port, &pin, &safe, &low)) { allPins = 0; continue; }
    int found = 0;
    for (int k = afterEarly; k < afterAf; k++) {
      int mport; uint32_t mpin;
      if (!model_gpio_init_entry(k, &mport, &mpin, NULL, NULL)) continue;
      if (mport == port && mpin == pin) found = 1;
    }
    if (!found) allPins = 0;
  }
  expect(allPins, "every bridge pin is configured in the AF stage");

  printf(failures ? "gpio_order: %d failure(s)\n" : "gpio_order: all tests passed\n", failures);
  return failures ? 1 : 0;
}
