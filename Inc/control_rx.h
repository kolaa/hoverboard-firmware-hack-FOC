/*
 * Control-RX readiness boundary.
 *
 * The control path must not consume commands that arrived while the firmware
 * was still starting up (melody, button release, EEPROM, timers), and an ARM
 * request must not look fresh just because the boundary was crossed: at least
 * one real valid control frame has to be accepted afterwards.
 *
 * `inputControlRxStart` is the real boundary entry point. Hardware actions are
 * injected through ControlRxIo so the same function runs on the host.
 */
#ifndef CONTROL_RX_H
#define CONTROL_RX_H

#include <stdint.h>

typedef struct {
  uint8_t  open;                  /* transport may be consumed */
  uint8_t  haveValidControlFrame;  /* a real valid frame arrived since open */
  uint32_t generation;            /* incremented at every boundary */
  uint32_t discarded;             /* bytes offered while closed (diagnostics) */
} ControlRx;

typedef struct {
  void (*resetTransport)(void *ctx);   /* drop ring, parsers, pending flags */
  int  (*startTransport)(void *ctx);   /* start DMA; 1 on success */
  void (*resetPermission)(void *ctx);  /* ARM/neutral state */
} ControlRxIo;

void ControlRx_Init(ControlRx *rx);
void ControlRx_Open(ControlRx *rx);
void ControlRx_Close(ControlRx *rx);
int  ControlRx_IsOpen(const ControlRx *rx);
uint32_t ControlRx_Generation(const ControlRx *rx);

/* Returns 1 only when the boundary has been crossed. While closed the byte is
 * counted as discarded and the caller must not feed the application. */
int ControlRx_Accept(ControlRx *rx);

/* A real, checksum-valid control frame was accepted. */
void ControlRx_NoteValidFrame(ControlRx *rx);

/* ARM may be honoured only after the boundary AND a real valid frame. */
int ControlRx_ArmAllowed(const ControlRx *rx);

/* The boundary: reset the transport, start it, open the gate and reset the
 * permission state. Returns 1 if the transport started. */
int inputControlRxStart(ControlRx *rx, const ControlRxIo *io, void *ctx);

/* UART/DMA recovery: a restart is a new boundary and invalidates the previous
 * permission until a fresh valid CONTROL frame arrives. A failed restart
 * closes the gate. */
void inputControlRxRecover(ControlRx *rx, int transportStarted);

#endif /* CONTROL_RX_H */
