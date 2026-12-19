/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Pure helper functions for the USART Rx circular DMA buffers.
  */

#include "dma_ring.h"

uint32_t DmaRing_NewData(DmaRingReader *r, uint32_t writeAbs, uint32_t size, uint8_t *overflow) {
  uint32_t delta = writeAbs - r->readAbs;

  *overflow = 0;
  if (delta >= size) {
    /* A complete buffer (or more) was overwritten: the oldest data is lost */
    *overflow = 1;
    delta     = 0;
  }
  r->readAbs = writeAbs;
  return delta;
}
