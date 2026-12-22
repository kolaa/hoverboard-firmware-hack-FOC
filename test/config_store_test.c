/*
 * B3: runtime legacy configuration store, USART/ST-RC profile.
 *
 * Uses the real read-only flash adapter over the mapped two-page model and a
 * HAL flash model that counts unlock/erase/program calls. Any write on load,
 * debug read or save is visible and fails the test.
 */
#include <stdio.h>
#include <string.h>
#include "stm32f1xx_hal.h"
#include "config.h"
#include "config_store.h"

#define PAGE0_ADDR 0x08010000u
#define PAGE1_ADDR 0x08020000u
#define PAGE_BYTES 2048u
#define VIRT_COUNT 19u

int host_flash_map(void);
int host_flash_unlock_attempts(void);
int host_flash_lock_attempts(void);
int host_flash_erase_attempts(void);
int host_flash_program_attempts(void);
int host_flash_bounds_errors(void);

static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static void put16(int page, uint32_t off, uint16_t value) {
  volatile uint8_t *p = (volatile uint8_t *)(uintptr_t)(page ? PAGE1_ADDR : PAGE0_ADDR);
  p[off] = (uint8_t)(value & 0xFFu);
  p[off + 1u] = (uint8_t)(value >> 8);
}

static void put_slot(int page, int slot, uint16_t data, uint16_t virt) {
  uint32_t off = 4u + (uint32_t)slot * 4u;
  put16(page, off, data);
  put16(page, off + 2u, virt);
}

static void page_clear(int page) {
  memset((void *)(uintptr_t)(page ? PAGE1_ADDR : PAGE0_ADDR), 0xFF, PAGE_BYTES);
}

typedef struct {
  uint16_t val[VIRT_COUNT];
  uint8_t present[VIRT_COUNT];
} legacy_page_t;

static void legacy_default(legacy_page_t *p) {
  memset(p, 0, sizeof(*p));
  p->val[0] = (uint16_t)FLASH_WRITE_KEY;
  p->val[1] = 12000u;
  p->val[2] = 16000u;
  for (unsigned i = 0; i < VIRT_COUNT; i++) p->present[i] = 1;
  for (unsigned in = 0; in < INPUTS_NR; in++) {
    unsigned b = 3u + 8u * in;
    p->val[b + 0] = 2u;                /* type 2: middle-resting pot */
    p->val[b + 1] = (uint16_t)(int16_t)-1000;
    p->val[b + 2] = 0u;
    p->val[b + 3] = 1000u;
    p->val[b + 4] = 1u;                /* type 1: normal pot */
    p->val[b + 5] = (uint16_t)(int16_t)-500;
    p->val[b + 6] = 0u;
    p->val[b + 7] = 500u;
  }
  /* Only the fields required for the compiled input count are present. */
  for (unsigned i = 3u + 8u * INPUTS_NR; i < VIRT_COUNT; i++) p->present[i] = 0;
}

static void write_legacy_page(int page, const legacy_page_t *p) {
  page_clear(page);
  put16(page, 0u, 0x0000u);
  int slot = 0;
  for (unsigned i = 0; i < VIRT_COUNT; i++) {
    if (p->present[i]) {
      put_slot(page, slot++, p->val[i], (uint16_t)(1000u + i));
    }
  }
}

static void write_valid_page(int page) {
  legacy_page_t p;
  legacy_default(&p);
  write_legacy_page(page, &p);
}

static void fresh_mapped(int valid_page) {
  (void)host_flash_map();
  page_clear(0);
  page_clear(1);
  if (valid_page >= 0) write_valid_page(valid_page);
}

static void test_valid_candidate_both_directions(void) {
  for (int dir = 0; dir < 2; dir++) {
    config_usart_snapshot_t snap;
    uint8_t before0[PAGE_BYTES], before1[PAGE_BYTES];
    fresh_mapped(dir);
    memcpy(before0, (const void *)(uintptr_t)PAGE0_ADDR, PAGE_BYTES);
    memcpy(before1, (const void *)(uintptr_t)PAGE1_ADDR, PAGE_BYTES);

    expect(config_store_load() == 1, dir ? "page1 valid: load returns 1" : "page0 valid: load returns 1");
    expect(config_store_status() == CONFIG_STORE_STATUS_LEGACY_CANDIDATE,
           "valid legacy page is a candidate");
    expect(config_store_get_usart_snapshot(&snap) == 1, "complete field set yields a snapshot");
    expect(snap.input_count == INPUTS_NR, "snapshot contains the compiled input count");
    expect(snap.write_key == (uint16_t)FLASH_WRITE_KEY, "write key matches the variant");
    expect(snap.i_max == 12000 && snap.n_max == 16000, "motor limits are preserved");
    expect(snap.input_typ[0][0] == 2 && snap.input_typ[0][1] == 1, "input types are preserved");
    expect(snap.input_min[0][0] == -1000 && snap.input_mid[0][0] == 0 && snap.input_max[0][0] == 1000,
           "signed input limits are preserved");
    expect(snap.input_max[0][1] == 500, "second channel limit is preserved");

    uint16_t v = 0;
    expect(config_store_debug_value(1001u, &v) == 1 && v == 12000u,
           "debug read returns the validated stored value");
    expect(config_store_debug_value(1018u, &v) == 0,
           "debug read does not expose an absent variable");

    /* USART targets need service-confirmed calibration before ARM. */
    expect(config_store_arm_allowed() == 0,
           "USART legacy candidate is not allowed to ARM without service confirmation");
    expect(config_store_save_legacy() == 0, "legacy save is explicitly rejected");
    expect(host_flash_unlock_attempts() == 0 && host_flash_lock_attempts() == 0 &&
           host_flash_erase_attempts() == 0 && host_flash_program_attempts() == 0,
           "load/debug/save perform no unlock, erase or program");
    expect(host_flash_bounds_errors() == 0, "all reads stay inside the two pages");
    expect(memcmp(before0, (const void *)(uintptr_t)PAGE0_ADDR, PAGE_BYTES) == 0 &&
           memcmp(before1, (const void *)(uintptr_t)PAGE1_ADDR, PAGE_BYTES) == 0,
           "no page byte changes during load/debug/save");
  }
}

static void test_empty_pages(void) {
  config_usart_snapshot_t snap;
  fresh_mapped(-1);
  expect(config_store_load() == 1, "two erased pages load as empty");
  expect(config_store_status() == CONFIG_STORE_STATUS_EMPTY, "empty status is reported");
  expect(config_store_get_usart_snapshot(&snap) == 0, "empty pages yield no calibration snapshot");
  uint16_t v = 0;
  expect(config_store_debug_value(1000u, &v) == 0, "empty pages expose no stored value");
  expect(config_store_arm_allowed() == 0, "empty pages do not authorize USART ARM");
  expect(config_store_save_legacy() == 0, "save stays rejected on empty pages");
  expect(host_flash_unlock_attempts() == 0 && host_flash_erase_attempts() == 0 &&
         host_flash_program_attempts() == 0,
         "empty startup performs no format/write/unlock");
}

static void test_ambiguous_pages(void) {
  config_usart_snapshot_t snap;
  /* Two VALID pages. */
  fresh_mapped(0);
  write_valid_page(1);
  expect(config_store_load() == 0, "two VALID pages are refused");
  expect(config_store_status() == CONFIG_STORE_STATUS_AMBIGUOUS, "two VALID is ambiguous");
  expect(config_store_get_usart_snapshot(&snap) == 0, "ambiguous pages yield no snapshot");

  /* RECEIVE + VALID. */
  fresh_mapped(0);
  put16(1, 0u, 0xEEEEu);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_AMBIGUOUS,
         "RECEIVE + VALID is ambiguous");

  /* Incomplete erase. */
  fresh_mapped(0);
  put16(1, 0u, 0xFFFFu);
  put16(1, 100u, 0x0000u);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_AMBIGUOUS,
         "incomplete erase is ambiguous");

  /* Dirty tail on the valid page. */
  fresh_mapped(0);
  put16(0, 4u + 100u * 4u, 0x5678u);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_AMBIGUOUS,
         "dirty tail is ambiguous");

  /* No path above may write. */
  expect(host_flash_unlock_attempts() == 0 && host_flash_erase_attempts() == 0 &&
         host_flash_program_attempts() == 0,
         "ambiguous startup performs no unlock/erase/program");
}

typedef void (*mutation_fn)(legacy_page_t *p);

static void mutate_nothing(legacy_page_t *p) { (void)p; }
static void mutate_wrong_key(legacy_page_t *p) { p->val[0] ^= 1u; }
static void mutate_missing_key(legacy_page_t *p) { p->present[0] = 0; }
static void mutate_missing_imax(legacy_page_t *p) { p->present[1] = 0; }
static void mutate_missing_nmax(legacy_page_t *p) { p->present[2] = 0; }
static void mutate_missing_input_max(legacy_page_t *p) { p->present[6] = 0; }
static void mutate_imax_zero(legacy_page_t *p) { p->val[1] = 0; }
static void mutate_imax_negative(legacy_page_t *p) { p->val[1] = (uint16_t)(int16_t)-1; }
static void mutate_imax_too_high(legacy_page_t *p) {
  p->val[1] = (uint16_t)(((I_MOT_MAX * A2BIT_CONV) << 4) + 1);
}
static void mutate_nmax_zero(legacy_page_t *p) { p->val[2] = 0; }
static void mutate_nmax_negative(legacy_page_t *p) { p->val[2] = (uint16_t)(int16_t)-1; }
static void mutate_nmax_too_high(legacy_page_t *p) { p->val[2] = (uint16_t)((N_MOT_MAX << 4) + 1); }
static void mutate_type_too_high(legacy_page_t *p) { p->val[3] = 4; }
static void mutate_min_equals_max(legacy_page_t *p) { p->val[6] = p->val[4]; }
static void mutate_min_above_max(legacy_page_t *p) { p->val[4] = p->val[6] + 1u; }
static void mutate_mid_below_min(legacy_page_t *p) { p->val[5] = (uint16_t)(int16_t)-1001; }
static void mutate_mid_above_max(legacy_page_t *p) { p->val[5] = 1001u; }
static void mutate_type2_mid_equals_min(legacy_page_t *p) { p->val[5] = p->val[4]; }
static void mutate_type2_mid_equals_max(legacy_page_t *p) { p->val[5] = p->val[6]; }
static void mutate_wrong_profile_key(legacy_page_t *p) { p->val[0] = 0x1001u; }
static void mutate_extra_input_field(legacy_page_t *p) { p->present[11] = 1; p->val[11] = 1; }
static void mutate_input_min_below_range(legacy_page_t *p) { p->val[4] = (uint16_t)(int16_t)-1001; }
static void mutate_input_max_above_range(legacy_page_t *p) { p->val[6] = 1001u; }
static void mutate_type1_mid_below_min(legacy_page_t *p) {
  p->val[3] = 1u; p->val[4] = 500u; p->val[5] = 0u; p->val[6] = 1000u;
}
static void mutate_type1_mid_above_max(legacy_page_t *p) {
  p->val[7] = 1u; p->val[8] = (uint16_t)(int16_t)-1000; p->val[9] = 1000u; p->val[10] = 500u;
}

static void expect_invalid_mutation(const char *name, mutation_fn mutate) {
  legacy_page_t p;
  legacy_default(&p);
  mutate(&p);
  fresh_mapped(-1);
  write_legacy_page(0, &p);
  config_usart_snapshot_t snap;
  int loaded = config_store_load();
  int got = config_store_get_usart_snapshot(&snap);
  char what[160];
  snprintf(what, sizeof(what), "%s: rejected without partial snapshot", name);
  expect(loaded == 0 && config_store_status() == CONFIG_STORE_STATUS_INVALID && got == 0, what);
  expect(host_flash_unlock_attempts() == 0 && host_flash_erase_attempts() == 0 &&
         host_flash_program_attempts() == 0, "rejected config performs no Flash write/unlock");
}

static void test_field_validation(void) {
  expect_invalid_mutation("wrong write key", mutate_wrong_key);
  expect_invalid_mutation("missing write key", mutate_missing_key);
  expect_invalid_mutation("missing i_max", mutate_missing_imax);
  expect_invalid_mutation("missing n_max", mutate_missing_nmax);
  expect_invalid_mutation("missing input max", mutate_missing_input_max);
  expect_invalid_mutation("i_max zero", mutate_imax_zero);
  expect_invalid_mutation("i_max negative", mutate_imax_negative);
  expect_invalid_mutation("i_max above machine limit", mutate_imax_too_high);
  expect_invalid_mutation("n_max zero", mutate_nmax_zero);
  expect_invalid_mutation("n_max negative", mutate_nmax_negative);
  expect_invalid_mutation("n_max above machine limit", mutate_nmax_too_high);
  expect_invalid_mutation("input type above 3", mutate_type_too_high);
  expect_invalid_mutation("input min equals max", mutate_min_equals_max);
  expect_invalid_mutation("input min above max", mutate_min_above_max);
  expect_invalid_mutation("input mid below min", mutate_mid_below_min);
  expect_invalid_mutation("input mid above max", mutate_mid_above_max);
  expect_invalid_mutation("type 2 mid equals min", mutate_type2_mid_equals_min);
  expect_invalid_mutation("type 2 mid equals max", mutate_type2_mid_equals_max);
  expect_invalid_mutation("key of another profile", mutate_wrong_profile_key);
  expect_invalid_mutation("input min below channel range", mutate_input_min_below_range);
  expect_invalid_mutation("input max above channel range", mutate_input_max_above_range);
  (void)mutate_nothing;

  /* An extra input field is an address conflict for the compiled schema. */
  legacy_page_t p;
  legacy_default(&p);
  mutate_extra_input_field(&p);
  fresh_mapped(-1);
  write_legacy_page(0, &p);
  config_usart_snapshot_t snap;
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_AMBIGUOUS &&
         config_store_get_usart_snapshot(&snap) == 0,
         "extra input field for compiled input count is rejected as an address conflict");
}

static void test_type1_unused_mid(void) {
  legacy_page_t p;
  legacy_default(&p);
  /* HOVERCAR-style normal-pot calibrations have mid outside [min,max];
   * the firmware ignores mid for type 1, so the loader must accept them. */
  mutate_type1_mid_below_min(&p);
  mutate_type1_mid_above_max(&p);
  fresh_mapped(-1);
  write_legacy_page(0, &p);
  config_usart_snapshot_t snap;
  expect(config_store_load() == 1 && config_store_get_usart_snapshot(&snap) == 1,
         "type 1 ignores unused mid ordering");
  expect(snap.input_typ[0][0] == 1 && snap.input_typ[0][1] == 1,
         "type 1 values are preserved");
  expect(snap.input_min[0][0] == 500 && snap.input_mid[0][0] == 0 && snap.input_max[0][0] == 1000,
         "type 1 first channel is preserved");
  expect(snap.input_min[0][1] == -1000 && snap.input_mid[0][1] == 1000 && snap.input_max[0][1] == 500,
         "type 1 second channel is preserved");
}

static void test_latest_value_wins(void) {
  fresh_mapped(-1);
  page_clear(0);
  page_clear(1);
  put16(0, 0u, 0x0000u);
  /* Older wrong key / zero limit are superseded by the later complete set. */
  put_slot(0, 0, 0x1001u, 1000u);
  put_slot(0, 1, 0u, 1001u);
  put_slot(0, 2, 0u, 1002u);
  int slot = 3;
  legacy_page_t p;
  legacy_default(&p);
  for (unsigned i = 0; i < VIRT_COUNT; i++) {
    if (p.present[i]) put_slot(0, slot++, p.val[i], (uint16_t)(1000u + i));
  }
  config_usart_snapshot_t snap;
  expect(config_store_load() == 1 && config_store_get_usart_snapshot(&snap) == 1,
         "later complete record wins over older invalid values");
  expect(snap.i_max == 12000 && snap.n_max == 16000, "latest limits are selected");

  /* A later wrong key overrides the earlier good key and must fail. */
  fresh_mapped(-1);
  page_clear(0);
  page_clear(1);
  put16(0, 0u, 0x0000u);
  slot = 0;
  for (unsigned i = 0; i < VIRT_COUNT; i++) {
    if (p.present[i]) put_slot(0, slot++, p.val[i], (uint16_t)(1000u + i));
  }
  put_slot(0, slot, 0x1001u, 1000u);
  expect(config_store_load() == 0 && config_store_status() == CONFIG_STORE_STATUS_INVALID,
         "latest wrong key overrides an older valid key");
}

static void test_no_write_counter_sensitivity(void) {
  (void)host_flash_map();
  int u0 = host_flash_unlock_attempts();
  int e0 = host_flash_erase_attempts();
  int p0 = host_flash_program_attempts();
  HAL_FLASH_Unlock();
  FLASH_EraseInitTypeDef erase;
  memset(&erase, 0, sizeof(erase));
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.PageAddress = PAGE0_ADDR;
  erase.NbPages = 1;
  uint32_t err = 0;
  (void)HAL_FLASHEx_Erase(&erase, &err);
  (void)HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD, PAGE0_ADDR, 0u);
  expect(host_flash_unlock_attempts() == u0 + 1 &&
         host_flash_erase_attempts() == e0 + 1 &&
         host_flash_program_attempts() == p0 + 1,
         "flash model counters detect deliberately reintroduced unlock/erase/program");
}

int main(void) {
  test_valid_candidate_both_directions();
  test_empty_pages();
  test_ambiguous_pages();
  test_field_validation();
  test_type1_unused_mid();
  test_latest_value_wins();
  test_no_write_counter_sensitivity();

  printf(failures ? "config store: %d failure(s)\n" : "config store: all tests passed\n", failures);
  return failures ? 1 : 0;
}
