/*
 * Control-RX readiness boundary.
 *
 * The control UART must not consume commands that arrived while the firmware
 * was still starting up (melody, button release, EEPROM, timers). The RX DMA
 * is started only at the boundary; every parser, ring position and pending
 * event is reset there, so an incomplete packet cannot continue across it.
 */
#ifndef CONTROL_RX_H
#define CONTROL_RX_H

#include <stdint.h>

typedef struct {
  uint8_t  open;         /* commands may be consumed */
  uint32_t generation;   /* incremented at every boundary */
  uint32_t discarded;    /* bytes offered while closed (diagnostics) */
} ControlRx;

void ControlRx_Init(ControlRx *rx);
void ControlRx_Open(ControlRx *rx);
void ControlRx_Close(ControlRx *rx);
int  ControlRx_IsOpen(const ControlRx *rx);
uint32_t ControlRx_Generation(const ControlRx *rx);

/* Returns 1 only when the boundary has been crossed. While closed the byte
 * is counted as discarded and the caller must not feed the application. */
int ControlRx_Accept(ControlRx *rx);

#endif /* CONTROL_RX_H */
