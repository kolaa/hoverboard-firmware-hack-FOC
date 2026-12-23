// Host test for the shared CRC16 module.
// Build & run: gcc -I Inc test/crc16_test.c Src/crc16.c -o test/crc16_test.exe && test/crc16_test.exe
#include <stdio.h>

#include "crc16.h"

static int failures = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                \
      failures++;                                                          \
    }                                                                      \
  } while (0)

int main(void) {
  const uint8_t vector[] = "123456789";

  // Standard CRC-16/CCITT-FALSE test vector
  CHECK(crc16CcittFalse(vector, 9) == 0x29B1);
  // Initial value for empty input
  CHECK(crc16CcittFalse(vector, 0) == 0xFFFF);
  // Single bit change must change the CRC
  uint8_t data[3] = {0x01, 0x02, 0x03};
  const uint16_t a = crc16CcittFalse(data, 3);
  data[1] ^= 0x01;
  CHECK(crc16CcittFalse(data, 3) != a);

  if (failures == 0) {
    printf("crc16: all tests passed\n");
    return 0;
  }
  printf("crc16: %d failure(s)\n", failures);
  return 1;
}
