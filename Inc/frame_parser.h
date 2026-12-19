/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Streaming frame parser for the USART DMA ring buffers.
  *
  * The parser is pure C (no HAL dependency) so it can be tested on a PC.
  */

#ifndef FRAME_PARSER_H
#define FRAME_PARSER_H

#include <stdint.h>

/* Must be at least the largest frame length used by the firmware
 * (iBUS SerialCommand = 32 bytes, SerialSideboard = 12 bytes). */
#define FRAME_PARSER_MAX_LEN 48

typedef struct {
  uint8_t  buf[FRAME_PARSER_MAX_LEN];  // complete frame, valid after FrameParser_Feed returns 1
  uint16_t len;                       // expected frame length
  uint16_t idx;                       // bytes accumulated so far
  uint8_t  sync0;                     // first expected byte (start of frame)
  uint8_t  sync1;                     // second expected byte
} FrameParser;

/* Initialize (or re-initialize) the parser: sync0/sync1 = first two frame bytes,
 * len = total frame length. */
void FrameParser_Init(FrameParser *p, uint8_t sync0, uint8_t sync1, uint16_t len);

/* Drop any partial frame, keep the configuration. */
void FrameParser_Reset(FrameParser *p);

/* Feed one byte. Returns 1 when a complete frame (p->len bytes starting with
 * sync0/sync1) is available in p->buf, 0 otherwise. The caller is responsible
 * for validating the frame content (e.g. checksum). */
uint8_t FrameParser_Feed(FrameParser *p, uint8_t byte);

/* Re-synchronize after the caller rejected a complete frame (e.g. bad checksum).
 * The bytes following the start of the rejected frame are parsed again; the
 * next possible frame start is not swallowed. Returns 1 if this already
 * produced another complete frame in p->buf (which the caller must validate
 * again), 0 otherwise. */
uint8_t FrameParser_Reject(FrameParser *p);

#endif  // FRAME_PARSER_H
