/*
 * B1: the early bridge setup must program all 12 pins with their real mask,
 * an explicit safe level, and must write the level before switching the pin
 * to output mode.
 */
#include <stdio.h>
#include "stm32f1xx_hal.h"
#include "board_startup.h"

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

int main(void) {
  model_reset();
  board_startup_early_inhibit();

  int inits = model_gpio_init_count();
  expect(inits == 13, "12 bridge pins plus the LED were initialized");

  int zeroMasks = 0;
  for (int i = 0; i < inits; i++) {
    uint32_t pin = 0;
    if (model_gpio_init_entry(i, NULL, &pin, NULL, NULL) && pin == 0) zeroMasks++;
  }
  expect(zeroMasks == 0, "no GPIO init call uses a zero pin mask");

  uint32_t count = board_startup_bridge_pin_count();
  expect(count == 12, "bridge pin table has 12 entries");

  int unique = 1, safeOk = 1, writtenOk = 1, odrOk = 1;
  for (uint32_t i = 0; i < count; i++) {
    uint8_t port = 0xFF;
    uint16_t pin = 0;
    uint32_t safe = 0xFFFFFFFFu;
    if (!board_startup_bridge_pin(i, &port, &pin, &safe)) { unique = 0; continue; }
    if (port > 2 || pin == 0) unique = 0;
    if (safe != GPIO_PIN_RESET) safeOk = 0;
    for (uint32_t j = i + 1; j < count; j++) {
      uint8_t p2; uint16_t pin2; uint32_t s2;
      if (board_startup_bridge_pin(j, &p2, &pin2, &s2) && p2 == port && pin2 == pin) unique = 0;
    }
    int found = 0;
    for (int k = 0; k < inits; k++) {
      int mport; uint32_t mpin, modr; int written;
      if (!model_gpio_init_entry(k, &mport, &mpin, &modr, &written)) continue;
      if (mport == port && mpin == pin) {
        found = 1;
        if (!written) writtenOk = 0;
        if (modr != safe) odrOk = 0;
      }
    }
    if (!found) unique = 0;
  }
  expect(unique, "all 12 bridge pins are distinct and were initialized");
  expect(safeOk, "every bridge output has an explicit safe level");
  expect(writtenOk, "the safe level is written before the pin becomes an output");
  expect(odrOk, "the output register already holds the safe level at init time");

  printf(failures ? "power_stage: %d failure(s)\n" : "power_stage: all tests passed\n", failures);
  return failures ? 1 : 0;
}
