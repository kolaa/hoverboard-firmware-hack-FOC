/*
 * B1: commands accumulated during startup must not create motion permission,
 * and crossing the readiness boundary alone must not make an ARM request look
 * fresh.
 *
 * This test calls the real inputControlRxStart() with injected transport
 * actions; the same function is used by util.c on the target.
 *
 * Frame: [0xCD 0xAB 0 0 0 0 checksum kind], checksum = kind ^ 0x5A.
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
static ControlRx permission;

static int armRequested;
static int neutralConfirmed;
static int moveFrames;

static int resetTransportCalls;
static int startTransportCalls;
static int resetPermissionCalls;
static int transportStarts = 1;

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
  neutralConfirmed = 0;
  moveFrames = 0;
}

static void modelResetTransport(void *ctx) {
  (void)ctx;
  resetTransportCalls++;
  FrameParser_Reset(&parser);
}
static int modelStartTransport(void *ctx) {
  (void)ctx;
  startTransportCalls++;
  return transportStarts;
}
static void modelResetPermission(void *ctx) {
  (void)ctx;
  resetPermissionCalls++;
  app_reset();
}
static const ControlRxIo modelIo = { modelResetTransport, modelStartTransport, modelResetPermission };

static void setup(void) {
  FrameParser_Init(&parser, 0xCD, 0xAB, FRAME_LEN);
  ControlRx_Init(&rx);
  ControlRx_Init(&permission);
  app_reset();
  resetTransportCalls = startTransportCalls = resetPermissionCalls = 0;
  transportStarts = 1;
}

static void boundary(void) {
  /* The real boundary function used by the firmware. */
  int ok = inputControlRxStart(&permission, &modelIo, NULL);
  (void)ok;
  ControlRx_Open(&rx);   /* transport gate for the modelled UART */
}

static void feed_byte(uint8_t b) {
  if (!FrameParser_Feed(&parser, b)) return;
  if (!ControlRx_Accept(&rx)) return;
  uint8_t kind = parser.buf[7];
  if (parser.buf[6] != (uint8_t)(kind ^ 0x5A)) return;   /* corrupted frame */
  if (kind == KIND_NEUTRAL || kind == KIND_MOVE) {
    ControlRx_NoteValidFrame(&permission);               /* a real CONTROL frame */
  }
  if (kind == KIND_NEUTRAL) {
    neutralConfirmed = 1;
  } else if (kind == KIND_MOVE) {
    neutralConfirmed = 0;
    moveFrames++;
  } else if (kind == KIND_ARM) {
    if (ControlRx_ArmAllowed(&permission)) {
      armRequested = 1;
      neutralConfirmed = 0;      /* a new neutral is required after ARM */
    }
  } else if (kind == KIND_DISARM) {
    armRequested = 0;
    neutralConfirmed = 0;
  }
}

static void feed_frame(uint8_t kind, int corrupt) {
  feed_byte(0xCD);
  feed_byte(0xAB);
  for (int i = 2; i < 6; i++) feed_byte(0x00);
  feed_byte(corrupt ? (uint8_t)(kind ^ 0xFF) : (uint8_t)(kind ^ 0x5A));
  feed_byte(kind);
}

static int canMove(void) { return armRequested && neutralConfirmed; }

int main(void) {
  /* Boundary mechanics: reset -> start -> permission reset, gate open. */
  setup();
  boundary();
  expect(resetTransportCalls == 1 && startTransportCalls == 1 && resetPermissionCalls == 1,
         "boundary resets the transport, starts it and resets permission");
  expect(ControlRx_IsOpen(&permission) == 1, "permission gate opens");
  expect(ControlRx_ArmAllowed(&permission) == 0, "no valid frame yet: ARM not allowed");

  /* A valid frame before the boundary is discarded. */
  setup();
  feed_frame(KIND_NEUTRAL, 0);
  feed_frame(KIND_ARM, 0);
  boundary();
  expect(ControlRx_ArmAllowed(&permission) == 0, "pre-boundary valid frames do not count");
  expect(armRequested == 0 && neutralConfirmed == 0, "pre-boundary ARM/neutral leave no permission");

  /* A packet split across the boundary cannot complete: the parser is reset. */
  setup();
  feed_byte(0xCD); feed_byte(0xAB); feed_byte(0x00);
  boundary();
  for (int i = 0; i < 5; i++) feed_byte(0x00);
  expect(ControlRx_ArmAllowed(&permission) == 0, "packet split across the boundary is discarded");

  /* Discarded byte counter and per-boundary generation. */
  setup();
  expect(ControlRx_Accept(&rx) == 0, "transport gate is closed before the boundary");
  expect(rx.discarded == 1, "offered byte is counted as discarded");
  uint32_t generation = ControlRx_Generation(&permission);
  boundary();
  expect(rx.discarded == 0, "discard counter restarts at the boundary");
  expect(ControlRx_Generation(&permission) == generation + 1, "each boundary has a new generation");

  /* Mandatory 1: start -> DISARM -> ARM without CONTROL -> reject. */
  setup();
  boundary();
  feed_frame(KIND_DISARM, 0);
  feed_frame(KIND_ARM, 0);
  expect(armRequested == 0, "ARM without any CONTROL frame is rejected");

  /* Mandatory 2: start -> corrupted CONTROL -> ARM -> reject. */
  setup();
  boundary();
  feed_frame(KIND_NEUTRAL, 1);
  feed_frame(KIND_ARM, 0);
  expect(armRequested == 0, "ARM after a corrupted CONTROL frame is rejected");

  /* Mandatory 3: start -> valid nonzero CONTROL -> ARM -> reject motion. */
  setup();
  boundary();
  feed_frame(KIND_MOVE, 0);
  expect(ControlRx_ArmAllowed(&permission) == 1, "valid CONTROL makes ARM allowed");
  feed_frame(KIND_ARM, 0);
  expect(armRequested == 1, "ARM itself is accepted after a valid CONTROL");
  expect(canMove() == 0, "nonzero CONTROL cannot move after ARM");

  /* Mandatory 4: start -> valid neutral CONTROL -> ARM -> wait for a new neutral. */
  setup();
  boundary();
  feed_frame(KIND_NEUTRAL, 0);
  feed_frame(KIND_ARM, 0);
  expect(armRequested == 1, "ARM after neutral CONTROL is accepted");
  expect(canMove() == 0, "motion waits for a new neutral after ARM");
  feed_frame(KIND_NEUTRAL, 0);
  expect(canMove() == 1, "a new neutral enables motion");

  /* DMA recovery invalidates the previous permission (B1-15). */
  setup();
  boundary();
  feed_frame(KIND_NEUTRAL, 0);
  expect(ControlRx_ArmAllowed(&permission) == 1, "neutral CONTROL grants ARM eligibility");
  inputControlRxRecover(&permission, 1);
  neutralConfirmed = 0;                       /* util.c resets it on recovery */
  expect(ControlRx_ArmAllowed(&permission) == 0, "successful DMA recovery invalidates permission");
  feed_frame(KIND_ARM, 0);
  expect(armRequested == 0, "ARM after recovery without a new CONTROL is rejected");
  feed_frame(KIND_NEUTRAL, 0);
  expect(ControlRx_ArmAllowed(&permission) == 1, "first new CONTROL after recovery restores eligibility");
  inputControlRxRecover(&permission, 0);
  expect(ControlRx_IsOpen(&permission) == 0, "failed DMA recovery closes the gate");
  feed_frame(KIND_NEUTRAL, 0);
  expect(ControlRx_ArmAllowed(&permission) == 0, "no permission after a failed recovery");

  /* Transport failure: the gate stays closed and permission is reset. */
  setup();
  transportStarts = 0;
  boundary();
  expect(ControlRx_IsOpen(&permission) == 0, "failed transport keeps the gate closed");
  expect(resetPermissionCalls == 1, "permission is reset even when the transport fails");

  printf(failures ? "startup_rx: %d failure(s)\n" : "startup_rx: all tests passed\n", failures);
  return failures ? 1 : 0;
}
