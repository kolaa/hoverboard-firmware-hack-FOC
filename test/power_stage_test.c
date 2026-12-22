/*
 * B1: the early bridge setup must program all 12 pins with their real mask,
 * an explicit gate-off level, and must write the level before switching the
 * pin to output mode.
 *
 * It also models the GPIO -> alternate-function transition. The low side is
 * configured with OISxN=1 and CCxNP=1, so the off-state pin level is not
 * proven; the test asserts that this stays an open hardware item instead of
 * freezing "low is always safe".
 */
#include <stdio.h>
#include "stm32f1xx_hal.h"
#include "board_startup.h"
#include "power_stage.h"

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
  int highSide = 0, lowSide = 0;
  for (uint32_t i = 0; i < count; i++) {
    uint8_t port = 0xFF;
    uint16_t pin = 0;
    uint32_t safe = 0xFFFFFFFFu;
    int low = -1;
    if (!board_startup_bridge_pin(i, &port, &pin, &safe, &low)) { unique = 0; continue; }
    if (port > 2 || pin == 0 || low < 0) unique = 0;
    if (low) lowSide++; else highSide++;
    if (safe != power_stage_gate_off_level(low ? POWER_STAGE_LOW_SIDE : POWER_STAGE_HIGH_SIDE)) safeOk = 0;
    for (uint32_t j = i + 1; j < count; j++) {
      uint8_t p2; uint16_t pin2; uint32_t s2; int l2;
      if (board_startup_bridge_pin(j, &p2, &pin2, &s2, &l2) && p2 == port && pin2 == pin) unique = 0;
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
  expect(highSide == 6 && lowSide == 6, "six high-side and six low-side outputs");
  expect(safeOk, "each role uses its explicit gate-off level");
  expect(writtenOk, "the gate-off level is written before the pin becomes an output");
  expect(odrOk, "the output register already holds the gate-off level at init time");

  /* Timer idle analysis, both interpretations. */
  printf("idle: HS raw=%u polarized=%u, LS raw=%u polarized=%u, gate-off=%u\n",
         power_stage_timer_idle_raw(POWER_STAGE_HIGH_SIDE),
         power_stage_timer_idle_polarized(POWER_STAGE_HIGH_SIDE),
         power_stage_timer_idle_raw(POWER_STAGE_LOW_SIDE),
         power_stage_timer_idle_polarized(POWER_STAGE_LOW_SIDE),
         power_stage_gate_off_level(POWER_STAGE_LOW_SIDE));
  expect(power_stage_timer_idle_raw(POWER_STAGE_HIGH_SIDE) == 0, "high side raw idle is OISx=0");
  expect(power_stage_timer_idle_raw(POWER_STAGE_LOW_SIDE) == 1, "low side raw idle is OISxN=1");
  expect(power_stage_idle_is_gate_off(POWER_STAGE_LOW_SIDE, 0) == 0,
         "raw low-side idle does not keep an active-high driver off");
  expect(power_stage_transition_proven_safe(POWER_STAGE_HIGH_SIDE) == 0,
         "high side not proven safe without hardware confirmation");
  expect(power_stage_transition_proven_safe(POWER_STAGE_LOW_SIDE) == 0,
         "low side not proven safe");
  expect(power_stage_hardware_confirmed() == 0, "hardware acceptance stays closed");

  printf(failures ? "power_stage: %d failure(s)\n" : "power_stage: all tests passed\n", failures);
  return failures ? 1 : 0;
}
