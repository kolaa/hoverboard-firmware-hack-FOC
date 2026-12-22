/*
 * B1: commands accumulated during startup must not create motion permission.
 * Uses the real FrameParser and the ControlRx boundary used by the UART path.
 *
 * Frame: [0xCD 0xAB 0x00 0x00 0x00 0x00 0x00 kind] (8 bytes).
 */
#include <stdio.h>
#include "frame_parser.h"
#include "control_rx.h"

#define FRAME_LEN 8
#define KIND_ARM     1
#define KIND_NEUTRAL 2
#define KIND_MOVE    3
#define KIND_DISARM  4

static FrameParser parser;
static ControlRx rx;
static int armRequested;
static int neutralFrames;
static int moveFrames;

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static void app_reset(void) {
  armRequested = 0;
  neutralFrames = 0;
  moveFrames = 0;
}

static void feed_byte(uint8_t b) {
  if (!FrameParser_Feed(&parser, b)) return;
  if (!ControlRx_Accept(&rx)) return;      /* complete frame while closed: dropped */
  uint8_t kind = parser.buf[7];
  if (kind == KIND_ARM) armRequested = 1;
  else if (kind == KIND_NEUTRAL) neutralFrames++;
  else if (kind == KIND_DISARM) { armRequested = 0; neutralFrames = 0; }
  else { neutralFrames = 0; moveFrames++; }
}

static void feed_frame(uint8_t kind) {
  feed_byte(0xCD);
  feed_byte(0xAB);
  for (int i = 2; i < 6; i++) feed_byte(0x00);
  feed_byte(0x00);
  feed_byte(kind);
}

static void boundary(void) {
  FrameParser_Reset(&parser);
  ControlRx_Open(&rx);
}

static void setup(void) {
  FrameParser_Init(&parser, 0xCD, 0xAB, FRAME_LEN);
  ControlRx_Init(&rx);
  app_reset();
}

int main(void) {
  /* ARM and neutral frames during the startup melody. */
  setup();
  for (int i = 0; i < 10; i++) feed_frame(KIND_NEUTRAL);
  feed_frame(KIND_ARM);
  expect(armRequested == 0, "ARM during startup is not applied");
  expect(neutralFrames == 0, "neutral frames during startup are not counted");
  expect(rx.discarded > 0, "startup traffic is counted as discarded");

  /* DISARM -> ARM -> neutral during startup. */
  setup();
  feed_frame(KIND_DISARM);
  feed_frame(KIND_ARM);
  feed_frame(KIND_NEUTRAL);
  boundary();
  expect(armRequested == 0 && neutralFrames == 0, "startup DISARM/ARM/neutral leaves no permission");

  /* Incomplete packet across the readiness boundary. */
  setup();
  feed_byte(0xCD); feed_byte(0xAB); feed_byte(0x00);
  boundary();
  feed_byte(0x00); feed_byte(0x00); feed_byte(0x00); feed_byte(0x00); feed_byte(KIND_NEUTRAL);
  expect(neutralFrames == 0, "a packet split across the boundary is discarded");

  /* First fresh command after readiness. */
  setup();
  boundary();
  uint32_t gen = ControlRx_Generation(&rx);
  feed_frame(KIND_MOVE);
  expect(moveFrames == 1 && neutralFrames == 0, "first fresh command is processed");
  feed_frame(KIND_NEUTRAL);
  expect(neutralFrames == 1, "fresh neutral is counted");
  feed_frame(KIND_ARM);
  expect(armRequested == 1, "fresh ARM after readiness is accepted");
  boundary();
  expect(ControlRx_Generation(&rx) == gen + 1, "each boundary has a new generation");
  expect(ControlRx_IsOpen(&rx) == 1, "the boundary keeps RX open");

  printf(failures ? "startup_rx: %d failure(s)\n" : "startup_rx: all tests passed\n", failures);
  return failures ? 1 : 0;
}
