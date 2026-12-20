/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF).
  */

#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>

uint16_t crc16CcittFalse(const uint8_t *data, uint32_t len);

#endif  // CRC16_H
