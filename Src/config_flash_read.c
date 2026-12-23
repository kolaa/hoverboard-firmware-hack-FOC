#include "config_flash_read.h"
#include "board_profile.h"

_Static_assert(BOARD_EEPROM_PAGE0 == 0x08010000u,
               "board profile EEPROM page 0 address differs from the ROS layout");
_Static_assert(BOARD_EEPROM_PAGE1 == 0x08020000u,
               "board profile EEPROM page 1 address differs from the ROS layout");
_Static_assert(BOARD_FLASH_PAGE_BYTES == 2048u,
               "board profile Flash page size differs from the ROS layout");

int config_flash_read_word(void *ctx, uint32_t address, uint16_t *value) {
  (void)ctx;
  const board_profile_t *profile = board_profile_get();
  if (!profile || !value) return -1;
  if ((address & 1u) != 0u) return -1;

  uint32_t offset0 = address - profile->eeprom_page0;
  uint32_t offset1 = address - profile->eeprom_page1;
  int in0 = (address >= profile->eeprom_page0) &&
            (offset0 <= BOARD_FLASH_PAGE_BYTES - 2u);
  int in1 = (address >= profile->eeprom_page1) &&
            (offset1 <= BOARD_FLASH_PAGE_BYTES - 2u);
  if (!in0 && !in1) return -1;

  *value = *(volatile uint16_t *)(uintptr_t)address;
  return 0;
}

void config_flash_read_uid(uint8_t uid[12]) {
#if defined(STM32F103xE)
  const volatile uint8_t *p = (const volatile uint8_t *)0x1FFFF7E8u;
  for (unsigned i = 0; i < 12u; i++) uid[i] = p[i];
#else
  for (unsigned i = 0; i < 12u; i++) uid[i] = 0u;
#endif
}
