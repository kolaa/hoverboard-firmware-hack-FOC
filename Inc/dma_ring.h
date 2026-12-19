/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Pure helper functions for the USART Rx circular DMA buffers.
  * No HAL dependency, so they can be tested on a PC.
  */

#ifndef DMA_RING_H
#define DMA_RING_H

#include <stdint.h>

/* Absolute write position of a circular DMA buffer:
 * - wraps:   number of completed buffer turns (full transfer events)
 * - counter: remaining DMA transfer count (0..size)
 * - size:    buffer length in bytes
 * Returns the total number of bytes written since the DMA was started. */
static inline uint32_t DmaRing_WritePos(uint32_t wraps, uint32_t counter, uint32_t size) {
  return wraps * size + (size - counter);
}

typedef struct {
  uint32_t readAbs;   // absolute position already processed
} DmaRingReader;

/* Number of new bytes available since the last call (0..size-1).
 * If more than a complete buffer was received in the meantime, the oldest data
 * is already overwritten: *overflow is set to 1, 0 is returned and the reader is
 * resynchronized to writeAbs. */
uint32_t DmaRing_NewData(DmaRingReader *r, uint32_t writeAbs, uint32_t size, uint8_t *overflow);

#endif  // DMA_RING_H
