/*
 * B4 integration: config_store selection of new-format snapshots alongside
 * legacy pages, binding/UID checks, interrupted-save state and USART ARM gate.
 */
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "config.h"
#include "board_profile.h"
#include "config_store.h"
#include "config_snapshot.h"
#include "config_inspector.h"
#include "config_flash_read.h"

#define PAGE0_ADDR 0x08010000u
#define PAGE1_ADDR 0x08020000u
#define PAGE_BYTES 2048u

int host_flash_map(void);
int host_flash_unlock_attempts(void);
int host_flash_lock_attempts(void);
int host_flash_erase_attempts(void);
int host_flash_program_attempts(void);

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

static uint16_t variant_code(void) {
#if defined(VARIANT_TRANSPOTTER)
  return CONFIG_VARIANT_CODE_TRANSPOTTER;
#else
  return CONFIG_VARIANT_CODE_USART;
#endif
}

static config_snapshot_rules_t build_rules(void) {
  config_snapshot_rules_t r;
  memset(&r, 0, sizeof(r));
  const board_profile_t *p = board_profile_get();
  r.binding.profile_id = (uint16_t)p->id;
  r.binding.board_variant = (uint16_t)BOARD_VARIANT;
  r.binding.variant_code = variant_code();
#if defined(VARIANT_TRANSPOTTER)
  r.binding.schema_id = CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER;
  r.input_count = 0u;
#else
  r.binding.schema_id = CONFIG_SNAPSHOT_SCHEMA_USART;
  r.input_count = (uint8_t)INPUTS_NR;
  r.i_max_limit = (int32_t)((I_MOT_MAX * A2BIT_CONV) << 4);
  r.n_max_limit = (int32_t)(N_MOT_MAX << 4);
  r.input_min[0] = -1000; r.input_max[0] = 1000;
  r.input_min[1] = -1000; r.input_max[1] = 1000;
#endif
  r.transpotter_min_cm = 20u;
  r.transpotter_max_cm = 260u;
  return r;
}

static config_logical_t build_logical(uint32_t generation) {
  config_logical_t l;
  memset(&l, 0, sizeof(l));
  l.generation = generation;
#if defined(VARIANT_TRANSPOTTER)
  l.schema_id = CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER;
  l.transpotter_distance_mm = 1000u;
#else
  l.schema_id = CONFIG_SNAPSHOT_SCHEMA_USART;
  l.input_count = (uint8_t)INPUTS_NR;
  l.i_max_left = 12000;
  l.i_max_right = 11000;
  l.n_max_left = 16000;
  l.n_max_right = 15000;
  for (uint8_t i = 0; i < l.input_count; i++) {
    l.input_typ[i][0] = 2u;
    l.input_min[i][0] = -1000;
    l.input_mid[i][0] = 0;
    l.input_max[i][0] = 1000;
    l.input_typ[i][1] = 1u;
    l.input_min[i][1] = -500;
    l.input_mid[i][1] = 0;
    l.input_max[i][1] = 500;
  }
#endif
  return l;
}

static void put_page(int page, const uint8_t image[PAGE_BYTES]) {
  memcpy((void *)(uintptr_t)(page ? PAGE1_ADDR : PAGE0_ADDR), image, PAGE_BYTES);
}

static void put_new_page(int page, const config_snapshot_rules_t *r, const config_logical_t *l,
                         uint16_t commit) {
  uint8_t image[PAGE_BYTES];
  uint16_t n = config_snapshot_encode(l, &r->binding, r, commit, image, sizeof(image));
  if (n == 0u) { printf("FAIL: cannot encode fixture\n"); failures++; return; }
  put_page(page, image);
}

static void fresh_map(void) {
  (void)host_flash_map();
}

static void expect_no_writes(void) {
  expect(host_flash_unlock_attempts() == 0 && host_flash_lock_attempts() == 0 &&
         host_flash_erase_attempts() == 0 && host_flash_program_attempts() == 0,
         "config load performs no Flash write/unlock");
}

#if !defined(VARIANT_TRANSPOTTER)
static void put_legacy_usart_page(int page) {
  uint8_t p[PAGE_BYTES];
  memset(p, 0xFF, sizeof(p));
  p[0] = 0x00; p[1] = 0x00;
  uint16_t vals[11] = {
    (uint16_t)FLASH_WRITE_KEY, 12000u, 16000u,
    2u, (uint16_t)(int16_t)-1000, 0u, 1000u,
    1u, (uint16_t)(int16_t)-500, 0u, 500u
  };
  for (int i = 0; i < 11; i++) {
    uint16_t off = (uint16_t)(4 + 4 * i);
    p[off] = (uint8_t)(vals[i] & 0xFFu);
    p[off + 1] = (uint8_t)(vals[i] >> 8);
    uint16_t virt = (uint16_t)(1000 + i);
    p[off + 2] = (uint8_t)(virt & 0xFFu);
    p[off + 3] = (uint8_t)(virt >> 8);
  }
  put_page(page, p);
}
#endif

static void test_new_valid(void) {
  config_snapshot_rules_t r = build_rules();
  config_logical_t l = build_logical(1u);
  for (int dir = 0; dir < 2; dir++) {
    fresh_map();
    put_new_page(dir, &r, &l, CONFIG_SNAPSHOT_COMMIT);
    expect(config_store_load() == 1 && config_store_status() == CONFIG_STORE_STATUS_NEW_VALID,
           "new-format snapshot is accepted as NEW_VALID");
    expect(config_store_arm_allowed() == 1, "validated new-format snapshot authorizes ARM");
#if defined(VARIANT_TRANSPOTTER)
    uint16_t dist = 0;
    expect(config_store_get_transpotter_distance(&dist) == 1 && dist == 1000u,
           "new Transpotter snapshot preserves distance");
    uint16_t dv = 0;
    expect(config_store_debug_value(1337u, &dv) == 1 && dv == 1000u,
           "debug read maps Transpotter 1337 from the new snapshot");
#else
    config_usart_snapshot_t s;
    expect(config_store_get_usart_snapshot(&s) == 1 && s.input_count == INPUTS_NR,
           "new USART snapshot is published as one complete snapshot");
    expect(s.i_max_left == 12000 && s.i_max_right == 11000 &&
           s.n_max_left == 16000 && s.n_max_right == 15000,
           "both motor limits are preserved independently");
    expect(s.input_min[0][0] == -1000 && s.input_max[0][1] == 500,
           "channel fields are preserved");
    uint16_t dv = 0;
    expect(config_store_debug_value(1001u, &dv) == 1 && dv == 12000u,
           "debug read maps virtual addresses from the new snapshot");
#endif
    expect(config_store_save_legacy() == 0, "legacy save remains explicitly rejected");
    expect_no_writes();

    /* The old legacy reader must not accept a new-format page as VALID. */
    config_inspection_t old_view;
#if defined(VARIANT_TRANSPOTTER)
    const uint16_t old_allowed[] = { 1337u };
    (void)config_store_inspect(config_flash_read_word, NULL, old_allowed, 1u, &old_view);
#else
    uint16_t old_allowed[19];
    for (unsigned i = 0; i < 19u; i++) old_allowed[i] = (uint16_t)(1000u + i);
    (void)config_store_inspect(config_flash_read_word, NULL, old_allowed, 11u, &old_view);
#endif
    expect(old_view.pages[dir].state == CONFIG_PAGE_UNKNOWN_HEADER &&
           old_view.status == CONFIG_INSPECT_AMBIGUOUS,
           "legacy reader refuses a new-format page instead of formatting it");
  }
}

static void test_new_interrupted_and_invalid(void) {
  config_snapshot_rules_t r = build_rules();
  config_logical_t l1 = build_logical(1u), l2 = build_logical(2u);

  /* Valid previous + incomplete new save -> previous retained, ARM blocked. */
  fresh_map();
  put_new_page(0, &r, &l1, CONFIG_SNAPSHOT_COMMIT);
  put_new_page(1, &r, &l2, 0xFFFFu);
  expect(config_store_load() == 1 && config_store_status() == CONFIG_STORE_STATUS_INTERRUPTED,
         "valid + incomplete new page reports INTERRUPTED");
  expect(config_store_arm_allowed() == 0, "interrupted save blocks ARM until service confirmation");
#if defined(VARIANT_TRANSPOTTER)
  uint16_t dist = 0;
  expect(config_store_get_transpotter_distance(&dist) == 1 && dist == 1000u,
         "previous Transpotter snapshot remains readable");
#else
  config_usart_snapshot_t s;
  expect(config_store_get_usart_snapshot(&s) == 1 && s.i_max_left == 12000,
         "previous USART snapshot remains readable");
#endif
  expect_no_writes();

  /* Equal generation and gap are invalid. */
  fresh_map();
  put_new_page(0, &r, &l1, CONFIG_SNAPSHOT_COMMIT);
  put_new_page(1, &r, &l1, CONFIG_SNAPSHOT_COMMIT);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_INVALID &&
         config_store_arm_allowed() == 0, "equal new-format generations are INVALID");
  expect_no_writes();

  config_logical_t l3 = build_logical(3u);
  fresh_map();
  put_new_page(0, &r, &l1, CONFIG_SNAPSHOT_COMMIT);
  put_new_page(1, &r, &l3, CONFIG_SNAPSHOT_COMMIT);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_INVALID,
         "generation gap is INVALID");
  expect_no_writes();

  /* Corrupt completed snapshot must not fall back to the older page. */
  fresh_map();
  put_new_page(0, &r, &l1, CONFIG_SNAPSHOT_COMMIT);
  put_new_page(1, &r, &l2, CONFIG_SNAPSHOT_COMMIT);
  uint8_t *p1 = (uint8_t *)(uintptr_t)PAGE1_ADDR;
  p1[48] ^= 0x01u;
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_INVALID,
         "corrupt completed snapshot invalidates selection");
  expect_no_writes();

  /* Foreign UID binding. */
  fresh_map();
  config_logical_t foreign_l = build_logical(1u);
  config_snapshot_rules_t foreign_r = r;
  foreign_r.binding.uid[0] = 0x99u;
  uint8_t image[PAGE_BYTES];
  if (config_snapshot_encode(&foreign_l, &foreign_r.binding, &foreign_r,
                             CONFIG_SNAPSHOT_COMMIT, image, sizeof(image)) != 0u) {
    put_page(0, image);
    expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_INVALID,
           "foreign UID new snapshot is INVALID");
    expect_no_writes();
  } else {
    expect(0, "foreign fixture encoding");
  }
}

#if !defined(VARIANT_TRANSPOTTER)
static void test_legacy_new_migration_required(void) {
  config_snapshot_rules_t r = build_rules();
  config_logical_t l = build_logical(1u);
  fresh_map();
  put_legacy_usart_page(0);
  put_new_page(1, &r, &l, CONFIG_SNAPSHOT_COMMIT);
  expect(config_store_load() == 0 &&
         config_store_status() == CONFIG_STORE_STATUS_MIGRATION_REQUIRED,
         "legacy + new snapshot simultaneously requires service verification");
  expect(config_store_arm_allowed() == 0, "migration-required state blocks ARM");
  expect_no_writes();

  fresh_map();
  put_legacy_usart_page(0);
  put_new_page(1, &r, &l, 0xFFFFu);
  expect(config_store_load() == 0 &&
         config_store_status() == CONFIG_STORE_STATUS_MIGRATION_REQUIRED,
         "interrupted migration also requires service verification");
  expect_no_writes();
}
#endif

int main(void) {
  test_new_valid();
  test_new_interrupted_and_invalid();
#if !defined(VARIANT_TRANSPOTTER)
  test_legacy_new_migration_required();
#endif
  printf(failures ? "config store b4: %d failure(s)\n" : "config store b4: all tests passed\n", failures);
  return failures ? 1 : 0;
}
