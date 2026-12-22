/*
 * Output-inhibit latch and diagnostic first cause.
 *
 * The latch starts inhibited on reset. Normal startup may authorize outputs
 * only after every early check passed. A latched diagnostic reason can never
 * be cleared in the running image, and no UART/debug command can lift it.
 */
#ifndef BOARD_SAFETY_H
#define BOARD_SAFETY_H

#include <stdint.h>

/* Immutable image marker. Diagnostic images (the USART profile targets until
 * B2-B5 and hardware acceptance) can never authorize propulsion, even after a
 * healthy start and a valid ARM request. Set at build time only. */
#ifndef BOARD_DIAGNOSTIC_IMAGE
#define BOARD_DIAGNOSTIC_IMAGE 0
#endif

typedef enum {
  BOARD_DIAG_NONE = 0,
  BOARD_DIAG_CLOCK_INIT,
  BOARD_DIAG_WATCHDOG_INIT,
  BOARD_DIAG_POWER_UNSTABLE,
  BOARD_DIAG_PROFILE_MISMATCH,
  BOARD_DIAG_CONFIG_INVALID,
  BOARD_DIAG_ADC_CAL,
  BOARD_DIAG_ADC_STALE,
  BOARD_DIAG_DMA_ERROR,
  BOARD_DIAG_FOC_DEADLINE,
  BOARD_DIAG_OUTPUT_INHIBIT
} board_diag_reason_t;

void board_safety_init(void);
void board_safety_latch(board_diag_reason_t reason);
board_diag_reason_t board_safety_first_cause(void);
int board_safety_outputs_inhibited(void);
int board_safety_image_is_diagnostic(void);
/* Clears the startup inhibit only if nothing was latched. Returns 1 on success. */
int board_safety_authorize_startup(void);
/* The single gate used by the arming path and by the FOC interrupt. */
int board_safety_allow_enable(int requested);
const char *board_diag_name(board_diag_reason_t reason);

#endif /* BOARD_SAFETY_H */
