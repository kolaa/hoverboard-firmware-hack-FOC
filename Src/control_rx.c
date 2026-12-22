#include "control_rx.h"

void ControlRx_Init(ControlRx *rx) {
  rx->open = 0;
  rx->haveValidControlFrame = 0;
  rx->generation = 0;
  rx->discarded = 0;
}

void ControlRx_Open(ControlRx *rx) {
  rx->open = 1;
  rx->haveValidControlFrame = 0;   /* nothing from before the boundary counts */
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

void ControlRx_NoteValidFrame(ControlRx *rx) {
  if (rx->open) rx->haveValidControlFrame = 1;
}

int ControlRx_ArmAllowed(const ControlRx *rx) {
  return rx->open && rx->haveValidControlFrame;
}

int inputControlRxStart(ControlRx *rx, const ControlRxIo *io, void *ctx) {
  if (!rx || !io) return 0;

  if (io->resetTransport) io->resetTransport(ctx);

  int started = io->startTransport ? io->startTransport(ctx) : 0;
  if (started) {
    ControlRx_Open(rx);
  } else {
    ControlRx_Close(rx);
  }

  /* Permission is reset even if the transport failed to start. */
  if (io->resetPermission) io->resetPermission(ctx);
  return started;
}

void inputControlRxRecover(ControlRx *rx, int transportStarted) {
  if (transportStarted) {
    ControlRx_Open(rx);     /* new generation, haveValidControlFrame = 0 */
  } else {
    ControlRx_Close(rx);
  }
}
