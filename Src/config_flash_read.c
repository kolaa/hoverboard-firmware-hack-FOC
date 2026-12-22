#include "config_flash_read.h"
#include "config_inspector.h"
#include "board_profile.h"

_Static_assert(BOARD_EEPROM_PAGE0 == CONFIG_INSPECTOR_PAGE0_ADDR,
               "board profile EEPROM page 0 address differs from the inspector");
_Static_assert(BOARD_EEPROM_PAGE1 == CONFIG_INSPECTOR_PAGE1_ADDR,
               "board profile EEPROM page 1 address differs from the inspector");
_Static_assert(BOARD_FLASH_PAGE_BYTES == CONFIG_INSPECTOR_PAGE_BYTES,
               "board profile Flash page size differs from the inspector");

int config_flash_read_word(void *ctx, uint32_t address, uint16_t *value) {
  (void)ctx;
  const board_profile_t *profile = board_profile_get();
  if (!profile || !value) return -1;
  if ((address & 1u) != 0u) return -1;

  uint32_t offset0 = address - profile->eeprom_page0;
  uint32_t offset1 = address - profile->eeprom_page1;
  int in0 = (address >= profile->eeprom_page0) &&
            (offset0 <= CONFIG_INSPECTOR_PAGE_BYTES - 2u);
  int in1 = (address >= profile->eeprom_page1) &&
            (offset1 <= CONFIG_INSPECTOR_PAGE_BYTES - 2u);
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
