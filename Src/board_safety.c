#include "board_safety.h"

static volatile uint8_t inhibited = 1;      /* reset state: outputs inhibited */
static volatile uint8_t firstCause = BOARD_DIAG_NONE;
/* Compile-time constant: no runtime path can change it. */
static const uint8_t imageIsDiagnostic = (BOARD_DIAGNOSTIC_IMAGE != 0) ? 1 : 0;

void board_safety_init(void) {
  inhibited = 1;
  firstCause = BOARD_DIAG_NONE;
}

void board_safety_latch(board_diag_reason_t reason) {
  inhibited = 1;
  if (firstCause == BOARD_DIAG_NONE) {
    firstCause = (uint8_t)reason;
  }
}

board_diag_reason_t board_safety_first_cause(void) {
  return (board_diag_reason_t)firstCause;
}

int board_safety_outputs_inhibited(void) { return inhibited != 0; }

int board_safety_image_is_diagnostic(void) { return imageIsDiagnostic; }

int board_safety_authorize_startup(void) {
  if (imageIsDiagnostic) return 0;              /* never clears */
  if (firstCause != BOARD_DIAG_NONE) return 0;
  inhibited = 0;
  return 1;
}

int board_safety_allow_enable(int requested) {
  return requested && !inhibited && !imageIsDiagnostic;
}

const char *board_diag_name(board_diag_reason_t reason) {
  switch (reason) {
    case BOARD_DIAG_NONE:             return "NONE";
    case BOARD_DIAG_CLOCK_INIT:        return "CLOCK_INIT";
    case BOARD_DIAG_WATCHDOG_INIT:     return "WATCHDOG_INIT";
    case BOARD_DIAG_POWER_UNSTABLE:    return "POWER_UNSTABLE";
    case BOARD_DIAG_PROFILE_MISMATCH:  return "PROFILE_MISMATCH";
    case BOARD_DIAG_CONFIG_INVALID:    return "CONFIG_INVALID";
    case BOARD_DIAG_ADC_CAL:           return "ADC_CAL";
    case BOARD_DIAG_ADC_STALE:         return "ADC_STALE";
    case BOARD_DIAG_DMA_ERROR:         return "DMA_ERROR";
    case BOARD_DIAG_FOC_DEADLINE:      return "FOC_DEADLINE";
    case BOARD_DIAG_OUTPUT_INHIBIT:    return "OUTPUT_INHIBIT";
    default:                          return "UNKNOWN";
  }
}
