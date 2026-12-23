/*
 * Host tests for the read-only configuration store gate: EMPTY, NEW_VALID,
 * INTERRUPTED and INVALID classification, and the ARM permission predicate.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "config_store.h"
#include "config_snapshot.h"
#include "config_snapshot_fixture.h"
#include "board_profile.h"

#define PAGE0_ADDR 0x08010000u
#define PAGE1_ADDR 0x08020000u
#define PAGE_BYTES CONFIG_SNAPSHOT_PAGE_BYTES

int host_flash_map(void);

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

static void clear_pages(void) {
  (void)host_flash_map();
}

static void put_page(uint32_t addr, const uint8_t *page) {
  memcpy((void *)(uintptr_t)addr, page, PAGE_BYTES);
}

int main(void) {
  uint8_t page0[PAGE_BYTES];
  uint8_t page1[PAGE_BYTES];
  config_binding_t binding;
  config_snapshot_rules_t rules;
  config_logical_t gen1;
  config_usart_snapshot_t snap;

  fx_binding(&binding, 1);   /* host config_flash_read_uid() returns zeros */
  binding.profile_id = (uint16_t)BOARD_PROFILE_ID_ST_RC;
  binding.board_variant = (uint16_t)BOARD_VARIANT;
  fx_rules(&rules, &binding, 1u);
  fx_logical(&gen1, 1u, 1u, 4000, 8000);

  clear_pages();
  expect(config_store_load() == 1, "empty store loads without error");
  expect(config_store_status() == CONFIG_STORE_STATUS_EMPTY, "empty store status");
  expect(config_store_arm_allowed() == 0, "empty store forbids ARM");
  expect(config_store_get_usart_snapshot(&snap) == 0, "empty store has no snapshot");

  fx_encode_page(&gen1, &binding, &rules, page0, sizeof(page0));
  put_page(PAGE0_ADDR, page0);
  expect(config_store_load() == 1, "valid page loads");
  expect(config_store_status() == CONFIG_STORE_STATUS_NEW_VALID, "valid page status");
  expect(config_store_arm_allowed() == 1, "valid page allows ARM");
  expect(config_store_get_usart_snapshot(&snap) == 1 &&
         snap.input_count == 1u && snap.i_max_left == 4000 &&
         snap.i_max_right == 4000 && snap.n_max_left == 8000 &&
         snap.n_max_right == 8000 && snap.input_typ[0][0] == 2u,
         "valid snapshot is published");

  config_logical_t gen2;
  fx_logical(&gen2, 2u, 1u, 4100, 8100);
  fx_encode_page(&gen2, &binding, &rules, page1, sizeof(page1));
  put_page(PAGE1_ADDR, page1);
  expect(config_store_load() == 1, "two valid pages load");
  expect(config_store_status() == CONFIG_STORE_STATUS_NEW_VALID, "newer page status");
  expect(config_store_arm_allowed() == 1, "newer page allows ARM");
  expect(config_store_get_usart_snapshot(&snap) == 1 && snap.i_max_left == 4100,
         "newer generation snapshot is active");

  /* Valid page 0 + interrupted page 1: usable snapshot, but no ARM. */
  clear_pages();
  put_page(PAGE0_ADDR, page0);
  fx_encode_page(&gen2, &binding, &rules, page1, sizeof(page1));
  page1[CONFIG_SNAPSHOT_HEADER_SIZE + 24u] = 0xFFu;
  page1[CONFIG_SNAPSHOT_HEADER_SIZE + 25u] = 0xFFu;
  put_page(PAGE1_ADDR, page1);
  expect(config_store_load() == 1, "interrupted update loads");
  expect(config_store_status() == CONFIG_STORE_STATUS_INTERRUPTED,
         "interrupted update status");
  expect(config_store_arm_allowed() == 0, "interrupted update forbids ARM");
  expect(config_store_get_usart_snapshot(&snap) == 1 && snap.i_max_left == 4000,
         "interrupted update keeps the previous valid snapshot");

  /* Generation gap is ambiguous and must invalidate both pages. */
  clear_pages();
  put_page(PAGE0_ADDR, page0);
  config_logical_t gen3;
  fx_logical(&gen3, 3u, 1u, 4200, 8200);
  fx_encode_page(&gen3, &binding, &rules, page1, sizeof(page1));
  put_page(PAGE1_ADDR, page1);
  expect(config_store_load() == 0, "generation gap is rejected");
  expect(config_store_status() == CONFIG_STORE_STATUS_INVALID,
         "generation gap status INVALID");
  expect(config_store_arm_allowed() == 0, "generation gap forbids ARM");

  /* Corrupt page is terminal INVALID. */
  clear_pages();
  fx_encode_page(&gen1, &binding, &rules, page0, sizeof(page0));
  page0[0] ^= 0xFFu;
  put_page(PAGE0_ADDR, page0);
  expect(config_store_load() == 0, "corrupt page is rejected");
  expect(config_store_status() == CONFIG_STORE_STATUS_INVALID,
         "corrupt page status INVALID");
  expect(config_store_arm_allowed() == 0, "corrupt page forbids ARM");

  /* Legacy/random contents are not migrated and not accepted. */
  clear_pages();
  memset(page0, 0xAA, sizeof(page0));
  memset(page1, 0x55, sizeof(page1));
  put_page(PAGE0_ADDR, page0);
  put_page(PAGE1_ADDR, page1);
  expect(config_store_load() == 0, "legacy contents are rejected");
  expect(config_store_status() == CONFIG_STORE_STATUS_INVALID,
         "legacy contents status INVALID");
  expect(config_store_arm_allowed() == 0, "legacy contents forbid ARM");

  printf(failures ? "config_store: %d failure(s)\n"
                  : "config_store: all tests passed\n", failures);
  return failures ? 1 : 0;
}
