// Host test for the streaming frame parser (no HAL needed).
// Build & run: gcc -I Inc test/frame_parser_test.c Src/frame_parser.c -o test/frame_parser_test.exe && test/frame_parser_test.exe
#include <stdio.h>
#include <string.h>

#include "frame_parser.h"

static int failures = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
      failures++;                                                          \
    }                                                                      \
  } while (0)

static int feedAll(FrameParser *p, const uint8_t *data, int n) {
  int complete = 0;
  for (int i = 0; i < n; i++) {
    complete += FrameParser_Feed(p, data[i]) ? 1 : 0;
  }
  return complete;
}

/* --- Helpers for the 8 byte hoverboard command protocol --- */
#define CMD_LEN 8

static void makeCmd(uint8_t *f, int16_t steer, int16_t speed) {
  uint16_t start = 0xABCD;
  uint16_t chk   = (uint16_t)(start ^ (uint16_t)steer ^ (uint16_t)speed);
  f[0] = (uint8_t)start;  f[1] = (uint8_t)(start >> 8);
  f[2] = (uint8_t)steer;  f[3] = (uint8_t)(steer >> 8);
  f[4] = (uint8_t)speed;  f[5] = (uint8_t)(speed >> 8);
  f[6] = (uint8_t)chk;    f[7] = (uint8_t)(chk >> 8);
}

static int cmdValid(const uint8_t *f) {
  uint16_t start = (uint16_t)(f[0] | (f[1] << 8));
  int16_t  steer = (int16_t)(f[2] | (f[3] << 8));
  int16_t  speed = (int16_t)(f[4] | (f[5] << 8));
  uint16_t chk   = (uint16_t)(f[6] | (f[7] << 8));
  return start == 0xABCD && chk == (uint16_t)(start ^ (uint16_t)steer ^ (uint16_t)speed);
}

/* Feed a byte stream, validating complete frames and re-synchronizing on
 * rejected ones (same policy as the firmware). */
static void feedStream(FrameParser *p, const uint8_t *data, int n, int *accepted, int *rejected) {
  for (int i = 0; i < n; i++) {
    if (!FrameParser_Feed(p, data[i])) continue;
    while (1) {
      if (cmdValid(p->buf)) { (*accepted)++; break; }
      (*rejected)++;
      if (!FrameParser_Reject(p)) break;
    }
  }
}

int main(void) {
  FrameParser p;
  const uint8_t frame[6] = {0xCD, 0xAB, 0x10, 0x20, 0x30, 0x40};

  // 1. Whole frame in one go
  FrameParser_Init(&p, 0xCD, 0xAB, sizeof(frame));
  CHECK(feedAll(&p, frame, sizeof(frame)) == 1);
  CHECK(memcmp(p.buf, frame, sizeof(frame)) == 0);

  // 2. Frame split over several calls
  FrameParser_Init(&p, 0xCD, 0xAB, sizeof(frame));
  CHECK(feedAll(&p, frame, 3) == 0);
  CHECK(feedAll(&p, frame + 3, sizeof(frame) - 3) == 1);
  CHECK(memcmp(p.buf, frame, sizeof(frame)) == 0);

  // 3. Two frames back-to-back in a single stream
  FrameParser_Init(&p, 0xCD, 0xAB, sizeof(frame));
  const uint8_t two[12] = {0xCD, 0xAB, 1, 2, 3, 4, 0xCD, 0xAB, 5, 6, 7, 8};
  CHECK(feedAll(&p, two, sizeof(two)) == 2);
  CHECK(p.buf[0] == 0xCD && p.buf[1] == 0xAB && p.buf[5] == 8);

  // 4. Garbage before the frame
  FrameParser_Init(&p, 0xCD, 0xAB, sizeof(frame));
  const uint8_t garbage[9] = {0x00, 0x11, 0x22, 0xCD, 0xAB, 0x10, 0x20, 0x30, 0x40};
  CHECK(feedAll(&p, garbage, sizeof(garbage)) == 1);
  CHECK(memcmp(p.buf, frame, sizeof(frame)) == 0);

  // 5. False start byte followed by a real start
  FrameParser_Init(&p, 0xCD, 0xAB, sizeof(frame));
  const uint8_t falseStart[7] = {0xCD, 0x00, 0xCD, 0xAB, 0x10, 0x20, 0x30};
  CHECK(feedAll(&p, falseStart, sizeof(falseStart)) == 0);
  CHECK(FrameParser_Feed(&p, 0x40) == 1);   // completes the real frame
  CHECK(memcmp(p.buf, frame, sizeof(frame)) == 0);

  // 6. Repeated sync0 at the second position restarts the frame
  FrameParser_Init(&p, 0xCD, 0xAB, sizeof(frame));
  const uint8_t doubleSync[7] = {0xCD, 0xCD, 0xAB, 0x10, 0x20, 0x30, 0x40};
  CHECK(feedAll(&p, doubleSync, sizeof(doubleSync)) == 1);
  CHECK(memcmp(p.buf, frame, sizeof(frame)) == 0);

  // 7. 32 byte frame (iBUS size) works and reset drops a partial frame
  uint8_t big[32];
  for (int i = 0; i < 32; i++) big[i] = (uint8_t)(0x20 + i);
  big[0] = 0x20;
  big[1] = 0x40;
  FrameParser_Init(&p, 0x20, 0x40, sizeof(big));
  CHECK(feedAll(&p, big, 10) == 0);
  FrameParser_Reset(&p);
  CHECK(p.idx == 0);
  CHECK(feedAll(&p, big, sizeof(big)) == 1);
  CHECK(memcmp(p.buf, big, sizeof(big)) == 0);

  // 8. Re-synchronization after a truncated frame: the next good frame must be accepted
  {
    FrameParser p8;
    FrameParser_Init(&p8, 0xCD, 0xAB, CMD_LEN);
    int accepted = 0, rejected = 0;
    const uint8_t truncated[3] = {0xCD, 0xAB, 0x01};
    uint8_t good[CMD_LEN];
    makeCmd(good, 0, 0);
    feedStream(&p8, truncated, sizeof(truncated), &accepted, &rejected);
    feedStream(&p8, good, sizeof(good), &accepted, &rejected);
    CHECK(accepted == 1);
    CHECK(cmdValid(p8.buf));
  }

  // 9. One lost byte before a good frame
  {
    FrameParser p8;
    FrameParser_Init(&p8, 0xCD, 0xAB, CMD_LEN);
    int accepted = 0, rejected = 0;
    const uint8_t broken[7] = {0xCD, 0xAB, 0x11, 0x22, 0x33, 0x44, 0x55};  // 7 bytes: one missing
    uint8_t good[CMD_LEN];
    makeCmd(good, 10, 20);
    feedStream(&p8, broken, sizeof(broken), &accepted, &rejected);
    feedStream(&p8, good, sizeof(good), &accepted, &rejected);
    CHECK(accepted == 1);
  }

  // 10. One extra byte before a good frame
  {
    FrameParser p8;
    FrameParser_Init(&p8, 0xCD, 0xAB, CMD_LEN);
    int accepted = 0, rejected = 0;
    const uint8_t broken[7] = {0xCD, 0xAB, 0x01, 0x02, 0x03, 0x04, 0x05};
    uint8_t good[CMD_LEN];
    makeCmd(good, 0, 0);
    feedStream(&p8, broken, sizeof(broken), &accepted, &rejected);
    feedStream(&p8, good, sizeof(good), &accepted, &rejected);
    CHECK(accepted == 1);
  }

  // 11. Start header inside the payload of a rejected frame
  {
    FrameParser p8;
    FrameParser_Init(&p8, 0xCD, 0xAB, CMD_LEN);
    int accepted = 0, rejected = 0;
    uint8_t bad[CMD_LEN] = {0xCD, 0xAB, 0xCD, 0xAB, 0x01, 0x02, 0x03, 0x04};  // no valid checksum
    uint8_t good[CMD_LEN];
    makeCmd(good, -100, 250);
    feedStream(&p8, bad, sizeof(bad), &accepted, &rejected);
    feedStream(&p8, good, sizeof(good), &accepted, &rejected);
    CHECK(accepted == 1);
  }

  // 12. Several corrupted frames in a row, then a good one
  {
    FrameParser p8;
    FrameParser_Init(&p8, 0xCD, 0xAB, CMD_LEN);
    int accepted = 0, rejected = 0;
    uint8_t junk[24];
    for (int i = 0; i < 24; i++) junk[i] = (uint8_t)(0xCD + i);   // starts with CD AB at 0
    junk[0] = 0xCD; junk[1] = 0xAB;
    uint8_t good[CMD_LEN];
    makeCmd(good, 5, -5);
    feedStream(&p8, junk, sizeof(junk), &accepted, &rejected);
    feedStream(&p8, good, sizeof(good), &accepted, &rejected);
    CHECK(accepted == 1);
    CHECK(rejected >= 1);
  }

  if (failures == 0) {
    printf("frame_parser: all tests passed\n");
    return 0;
  }
  printf("frame_parser: %d failure(s)\n", failures);
  return 1;
}
