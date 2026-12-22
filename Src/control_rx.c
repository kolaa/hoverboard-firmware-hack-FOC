#include "control_rx.h"

void ControlRx_Init(ControlRx *rx) {
  rx->open = 0;
  rx->generation = 0;
  rx->discarded = 0;
}

void ControlRx_Open(ControlRx *rx) {
  rx->open = 1;
  rx->generation++;
  rx->discarded = 0;
}

void ControlRx_Close(ControlRx *rx) {
  rx->open = 0;
}

int ControlRx_IsOpen(const ControlRx *rx) { return rx->open != 0; }

uint32_t ControlRx_Generation(const ControlRx *rx) { return rx->generation; }

int ControlRx_Accept(ControlRx *rx) {
  if (rx->open) return 1;
  rx->discarded++;
  return 0;
}
