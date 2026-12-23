/*
 * Register-level startup adapter. All peripheral addresses live here, not in
 * the portable profile logic.
 */
#ifndef BOARD_STARTUP_H
#define BOARD_STARTUP_H

#include <stdint.h>
#include "board_safety.h"

/* Configure the bridge gate inputs as driven-safe-level outputs and force
 * MOE/AOE off before any alternate function is connected. */
void board_startup_early_inhibit(void);

/* Read-only view of the bridge pin table (host test / diagnostics).
 * Port index: 0=A, 1=B, 2=C; lowSide distinguishes OCxN from OCx.
 * Returns 1 for a valid entry. */
uint32_t board_startup_bridge_pin_count(void);
int board_startup_bridge_pin(uint32_t i, uint8_t *port, uint16_t *pin, uint32_t *safeLevel, int *lowSide);

/* Verify the configured system clock against the selected profile. */
int board_startup_clock_verify(void);

/* Verify SysTick (1 ms, HCLK, tick interrupt) before any HAL_Delay is used. */
int board_startup_systick_verify(void);

/* Prove the HAL tick advances, with a timeout independent of SysTick. */
int board_startup_tick_verify(void);

/* Verify IWDG/FWDGT prescaler and reload readback against the profile. */
int board_startup_watchdog_verify(void);

/* Compare the chip identity/Flash size with the selected profile. */
int board_startup_profile_verify(void);

/* Qualify the supply with PVD/LVD before EEPROM or long operations.
 * power_is_ok() returns the result of the last check (point check only). */
int board_startup_power_verify(void);
int board_startup_power_is_ok(void);

/* Raw point-in-time supply qualification; does not latch a sticky fault. */
int board_startup_power_is_stable_now(void);

/* Wait with outputs inhibited until the supply is continuously above PVD.
 * Must not be used to qualify a mid-run dip; runtime faults keep the bridge
 * inhibit latched and recover only through board_startup_power_recover(). */
void board_startup_power_wait_stable(void);

/* Force outputs off, wait for stable supply, then reset into normal startup.
 * Clears the sticky power-fault latch; the board returns DISARMED and needs a
 * fresh ARM/neutral sequence. Never returns. */
void board_startup_power_recover(void) __attribute__((noreturn));

/* Drive only the power-latch pin; never authorizes the bridges. */
void board_startup_power_hold(void);

/* Latch the reason and enter a terminal, LED-only safe state (never returns,
 * never enables outputs, does not assume a working UART or SysTick; the first
 * cause stays readable in RAM). */
void board_startup_fail(board_diag_reason_t reason) __attribute__((noreturn));

#endif /* BOARD_STARTUP_H */
