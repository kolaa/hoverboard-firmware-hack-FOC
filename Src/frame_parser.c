/**
  * This file is part of the hoverboard-firmware-hack project.
  *
  * Streaming frame parser for the USART DMA ring buffers.
  */

#include "frame_parser.h"

void FrameParser_Init(FrameParser *p, uint8_t sync0, uint8_t sync1, uint16_t len) {
  p->sync0 = sync0;
  p->sync1 = sync1;
  p->len   = (len > FRAME_PARSER_MAX_LEN) ? FRAME_PARSER_MAX_LEN : len;
  p->idx   = 0;
}

void FrameParser_Reset(FrameParser *p) {
  p->idx = 0;
}

uint8_t FrameParser_Feed(FrameParser *p, uint8_t byte) {
  if (p->idx == 0) {
    /* Hunt for the first sync byte */
    if (byte == p->sync0) {
      p->buf[0] = byte;
      p->idx    = 1;
    }
    return 0;
  }

  if (p->idx == 1) {
    if (byte == p->sync1) {
      p->buf[1] = byte;
      p->idx    = 2;
    } else if (byte == p->sync0) {
      /* The current byte can be the start of a new frame */
      p->buf[0] = byte;
    } else {
      p->idx = 0;
    }
    return 0;
  }

  p->buf[p->idx++] = byte;
  if (p->idx >= p->len) {
    p->idx = 0;
    return 1;
  }
  return 0;
}

uint8_t FrameParser_Reject(FrameParser *p) {
  uint8_t  tmp[FRAME_PARSER_MAX_LEN];
  uint16_t n = p->len;
  uint8_t  complete = 0;

  if (n > FRAME_PARSER_MAX_LEN) n = FRAME_PARSER_MAX_LEN;
  /* Copy first: feeding overwrites p->buf */
  for (uint16_t i = 0; i < n; i++) tmp[i] = p->buf[i];

  p->idx = 0;
  /* Skip the first byte: the rejected frame started there, a new frame can
   * only start after it. */
  for (uint16_t i = 1; i < n; i++) {
    if (FrameParser_Feed(p, tmp[i])) {
      complete = 1;
      break;
    }
  }
  return complete;
}
