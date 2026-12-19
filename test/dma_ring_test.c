// Host test for the DMA ring helpers (no HAL needed).
// Build & run: gcc -I Inc test/dma_ring_test.c Src/dma_ring.c -o test/dma_ring_test.exe && test/dma_ring_test.exe
#include <stdio.h>

#include "dma_ring.h"

static int failures = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
      failures++;                                                          \
    }                                                                      \
  } while (0)

int main(void) {
  const uint32_t SIZE = 256;

  // 1. Absolute write position
  CHECK(DmaRing_WritePos(0, SIZE, SIZE) == 0);        // nothing received yet
  CHECK(DmaRing_WritePos(0, SIZE - 10, SIZE) == 10);  // 10 bytes received
  CHECK(DmaRing_WritePos(1, SIZE, SIZE) == SIZE);     // exactly one full buffer
  CHECK(DmaRing_WritePos(1, SIZE - 10, SIZE) == SIZE + 10);
  CHECK(DmaRing_WritePos(2, 0, SIZE) == 2 * SIZE + SIZE);  // counter 0 = end of current turn

  // 2. No new data
  {
    DmaRingReader r = {0};
    uint8_t ovf;
    CHECK(DmaRing_NewData(&r, 0, SIZE, &ovf) == 0);
    CHECK(ovf == 0);
  }

  // 3. Partial buffer: no overflow
  {
    DmaRingReader r = {0};
    uint8_t ovf;
    CHECK(DmaRing_NewData(&r, 100, SIZE, &ovf) == 100);
    CHECK(ovf == 0);
    CHECK(r.readAbs == 100);
  }

  // 4. Crossed the wrap but less than a full buffer (review example):
  //    processed at 127, then HT(128), TC(0), current counter => position 1
  //    writeAbs = 1 * 256 + 1 = 257, delta = 130 -> no overflow
  {
    DmaRingReader r = {127};
    uint8_t ovf;
    uint32_t writeAbs = DmaRing_WritePos(1, SIZE - 1, SIZE);
    CHECK(writeAbs == 257);
    CHECK(DmaRing_NewData(&r, writeAbs, SIZE, &ovf) == 130);
    CHECK(ovf == 0);
  }

  // 5. Exactly one full buffer lost: overflow
  {
    DmaRingReader r = {10};
    uint8_t ovf;
    CHECK(DmaRing_NewData(&r, 10 + SIZE, SIZE, &ovf) == 0);
    CHECK(ovf == 1);
    CHECK(r.readAbs == 10 + SIZE);   // resynchronized
  }

  // 6. More than one buffer lost: overflow
  {
    DmaRingReader r = {0};
    uint8_t ovf;
    CHECK(DmaRing_NewData(&r, 3 * SIZE + 5, SIZE, &ovf) == 0);
    CHECK(ovf == 1);
  }

  // 7. After an overflow the next data is processed normally
  {
    DmaRingReader r = {0};
    uint8_t ovf;
    (void)DmaRing_NewData(&r, 2 * SIZE, SIZE, &ovf);
    CHECK(ovf == 1);
    CHECK(DmaRing_NewData(&r, 2 * SIZE + 7, SIZE, &ovf) == 7);
    CHECK(ovf == 0);
  }

  if (failures == 0) {
    printf("dma_ring: all tests passed\n");
    return 0;
  }
  printf("dma_ring: %d failure(s)\n", failures);
  return 1;
}
