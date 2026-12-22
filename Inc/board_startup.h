/*
 * Register-level startup adapter. All peripheral addresses live here, not in
 * the portable profile logic.
 */
#ifndef BOARD_STARTUP_H
#define BOARD_STARTUP_H

#include <stdint.h>
#include "board_safety.h"

/* Configure the bridge gate inputs as driven-low outputs and force MOE/AOE
 * off before any alternate function is connected. */
void board_startup_early_inhibit(void);

/* Verify the configured system clock against the selected profile. */
int board_startup_clock_verify(void);

/* Verify SysTick (1 ms, HCLK) before any HAL_Delay is used. */
int board_startup_systick_verify(void);

/* Verify IWDG/FWDGT prescaler and reload readback against the profile. */
int board_startup_watchdog_verify(void);

/* Compare the chip identity/Flash size with the selected profile. */
int board_startup_profile_verify(void);

/* Qualify the supply with PVD/LVD before EEPROM or long operations. */
int board_startup_power_verify(void);

/* Drive only the power-latch pin; never authorizes the bridges. */
void board_startup_power_hold(void);

/* Latch the reason, keep both bridges inhibited and never return. */
void board_startup_fail(board_diag_reason_t reason) __attribute__((noreturn));

#endif /* BOARD_STARTUP_H */
