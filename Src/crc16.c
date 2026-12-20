/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * CRC16-CCITT-FALSE (poly 0x1021, init 0xFFFF), same as the ROS2 driver.
  */

#include "crc16.h"

uint16_t crc16CcittFalse(const uint8_t *data, uint32_t len) {
  uint16_t crc = 0xFFFF;
  for (uint32_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (uint8_t b = 0; b < 8; b++) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}
