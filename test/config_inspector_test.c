/*
 * B3: read-only legacy EEPROM inspector.
 *
 * The backend is a pure two-page memory model with read counters and a
 * per-page fault injector. It has no write entry points at all; the test links
 * only config_inspector.c, so any reference to a Flash write function from the
 * inspector would fail to link.
 */
#include <stdio.h>
#include <string.h>
#include "config_inspector.h"

#define PAGE0 CONFIG_INSPECTOR_PAGE0_ADDR
#define PAGE1 CONFIG_INSPECTOR_PAGE1_ADDR
#define PAGE_BYTES CONFIG_INSPECTOR_PAGE_BYTES

static uint8_t pages[2][PAGE_BYTES];
static int failures;

static void expect(int cond, const char *what) {
  if (!cond) {
    printf("FAIL: %s\n", what);
    failures++;
  } else {
    printf("ok:   %s\n", what);
  }
}

static uint16_t get16(int page, uint32_t off) {
  return (uint16_t)(pages[page][off] | ((uint16_t)pages[page][off + 1] << 8));
}

static void put16(int page, uint32_t off, uint16_t value) {
  pages[page][off] = (uint8_t)(value & 0xFFu);
  pages[page][off + 1] = (uint8_t)(value >> 8);
}

typedef struct {
  int reads;
  int out_of_range;
  int fail[2];
  uint32_t fail_offset;
} fake_backend_t;

static int fake_read(void *ctx, uint32_t address, uint16_t *value) {
  fake_backend_t *b = (fake_backend_t *)ctx;
  int page = -1;
  uint32_t off = 0;
  if (address >= PAGE0 && address < PAGE0 + PAGE_BYTES) {
    page = 0;
    off = address - PAGE0;
  } else if (address >= PAGE1 && address < PAGE1 + PAGE_BYTES) {
    page = 1;
    off = address - PAGE1;
  } else {
    b->out_of_range++;
    return -1;
  }
  if ((off & 1u) != 0 || off + 1u >= PAGE_BYTES) {
    b->out_of_range++;
    return -1;
  }
  if (b->fail[page] && off == b->fail_offset) {
    return -1;
  }
  *value = get16(page, off);
  b->reads++;
  return 0;
}

static void backend_reset(fake_backend_t *b) {
  memset(b, 0, sizeof(*b));
}

static void page_all_ff(int page) {
  memset(pages[page], 0xFF, PAGE_BYTES);
}

static void put_slot(int page, int slot, uint16_t data, uint16_t virt) {
  uint32_t off = 4u + (uint32_t)slot * 4u;
  put16(page, off, data);       /* data first, then virtual address */
  put16(page, off + 2u, virt);
}

typedef enum {
  T_ERASED = 0,
  T_VALID,
  T_RECEIVE,
  T_UNKNOWN,
  T_INCOMPLETE_ERASE,
  T_DIRTY_TAIL,
  T_PARTIAL_SLOT,
  T_ADDRESS_CONFLICT,
  T_READ_ERROR
} test_page_state_t;

static const uint16_t allowed_two[] = { 1000u, 1001u };

static void build_page(int page, test_page_state_t state) {
  page_all_ff(page);
  switch (state) {
    case T_ERASED:
      break;
    case T_VALID:
      put16(page, 0u, 0x0000u);              /* VALID_PAGE */
      put_slot(page, 0, 0x1234u, 1000u);
      break;
    case T_RECEIVE:
      put16(page, 0u, 0xEEEEu);              /* RECEIVE_DATA */
      break;
    case T_UNKNOWN:
      put16(page, 0u, 0x1234u);
      break;
    case T_INCOMPLETE_ERASE:
      put16(page, 0u, 0xFFFFu);
      put16(page, 100u, 0x0000u);
      break;
    case T_DIRTY_TAIL:
      put16(page, 0u, 0x0000u);
      put_slot(page, 0, 0x1234u, 1000u);
      /* slot 1 is the first empty slot; slot 2 makes the tail dirty */
      put16(page, 4u + 2u * 4u, 0x5678u);
      break;
    case T_PARTIAL_SLOT:
      put16(page, 0u, 0x0000u);
      put16(page, 4u, 0x1234u);              /* data written, virt still FFFF */
      break;
    case T_ADDRESS_CONFLICT:
      put16(page, 0u, 0x0000u);
      put_slot(page, 0, 0x1234u, 0x7777u);   /* not in the allowed variant set */
      break;
    case T_READ_ERROR:
      put16(page, 0u, 0x0000u);
      put_slot(page, 0, 0x1234u, 1000u);
      break;
  }
}

static config_page_state_t expected_page_state(test_page_state_t state) {
  switch (state) {
    case T_ERASED: return CONFIG_PAGE_ERASED;
    case T_VALID: return CONFIG_PAGE_VALID;
    case T_RECEIVE: return CONFIG_PAGE_RECEIVE;
    case T_UNKNOWN: return CONFIG_PAGE_UNKNOWN_HEADER;
    case T_INCOMPLETE_ERASE: return CONFIG_PAGE_INCOMPLETE_ERASE;
    case T_DIRTY_TAIL: return CONFIG_PAGE_DIRTY_TAIL;
    case T_PARTIAL_SLOT: return CONFIG_PAGE_PARTIAL_SLOT;
    case T_ADDRESS_CONFLICT: return CONFIG_PAGE_ADDRESS_CONFLICT;
    case T_READ_ERROR: return CONFIG_PAGE_READ_ERROR;
  }
  return CONFIG_PAGE_UNKNOWN_HEADER;
}

static config_inspection_t inspect_pages(fake_backend_t *b, const uint16_t *allowed, uint8_t count) {
  config_inspection_t out;
  memset(&out, 0, sizeof(out));
  (void)config_store_inspect(fake_read, b, allowed, count, &out);
  return out;
}

static void test_all_state_combinations(void) {
  static const test_page_state_t states[] = {
    T_ERASED, T_VALID, T_RECEIVE, T_UNKNOWN, T_INCOMPLETE_ERASE,
    T_DIRTY_TAIL, T_PARTIAL_SLOT, T_ADDRESS_CONFLICT, T_READ_ERROR
  };
  const int n = (int)(sizeof(states) / sizeof(states[0]));
  for (int a = 0; a < n; a++) {
    for (int b = 0; b < n; b++) {
      fake_backend_t backend;
      config_inspection_t out;
      uint8_t before[2][PAGE_BYTES];
      char name[128];
      backend_reset(&backend);
      build_page(0, states[a]);
      build_page(1, states[b]);
      if (states[a] == T_READ_ERROR) { backend.fail[0] = 1; backend.fail_offset = 0; }
      if (states[b] == T_READ_ERROR) { backend.fail[1] = 1; backend.fail_offset = 0; }
      memcpy(before[0], pages[0], PAGE_BYTES);
      memcpy(before[1], pages[1], PAGE_BYTES);

      out = inspect_pages(&backend, allowed_two, 2);

      snprintf(name, sizeof(name), "page pair %d/%d page states", (int)states[a], (int)states[b]);
      expect(out.pages[0].state == expected_page_state(states[a]) &&
             out.pages[1].state == expected_page_state(states[b]), name);

      if (states[a] == T_ERASED && states[b] == T_ERASED) {
        snprintf(name, sizeof(name), "ERASED/ERASED -> EMPTY (%d/%d)", (int)states[a], (int)states[b]);
        expect(out.status == CONFIG_INSPECT_EMPTY && out.valid_page == -1, name);
      } else if (states[a] == T_VALID && states[b] == T_ERASED) {
        expect(out.status == CONFIG_INSPECT_LEGACY_CANDIDATE && out.valid_page == 0,
               "VALID/ERASED -> legacy candidate on page 0");
      } else if (states[a] == T_ERASED && states[b] == T_VALID) {
        expect(out.status == CONFIG_INSPECT_LEGACY_CANDIDATE && out.valid_page == 1,
               "ERASED/VALID -> legacy candidate on page 1");
      } else {
        snprintf(name, sizeof(name), "ambiguous pair %d/%d", (int)states[a], (int)states[b]);
        expect(out.status == CONFIG_INSPECT_AMBIGUOUS && out.valid_page == -1, name);
      }

      snprintf(name, sizeof(name), "no out-of-range read for pair %d/%d", (int)states[a], (int)states[b]);
      expect(backend.out_of_range == 0, name);
      if (states[a] != T_READ_ERROR && states[b] != T_READ_ERROR) {
        expect(backend.reads == 2 * (int)(PAGE_BYTES / 2u),
               "both pages are read completely before choosing");
      } else if (states[a] != states[b]) {
        expect(backend.reads >= (int)(PAGE_BYTES / 2u),
               "the other page is still classified after a read error");
      } else {
        expect(backend.fail[0] && backend.fail[1] && backend.reads == 0,
               "both read-error pages are still attempted before refusing");
      }
      expect(memcmp(before[0], pages[0], PAGE_BYTES) == 0 &&
             memcmp(before[1], pages[1], PAGE_BYTES) == 0,
             "inspection never changes either page");
    }
  }
}

static void test_valid_page_contents(void) {
  fake_backend_t backend;
  config_inspection_t out;
  uint16_t value = 0;

  /* Last value of a virtual address wins; data precedes the virtual address. */
  backend_reset(&backend);
  page_all_ff(0);
  page_all_ff(1);
  put16(0, 0u, 0x0000u);
  put_slot(0, 0, 111u, 1000u);
  put_slot(0, 1, 222u, 1001u);
  put_slot(0, 2, 333u, 1000u);
  out = inspect_pages(&backend, allowed_two, 2);
  expect(out.status == CONFIG_INSPECT_LEGACY_CANDIDATE && out.valid_page == 0,
         "valid page with duplicate virtual address is a candidate");
  expect(out.pages[0].occupied_slots == 3, "three occupied slots are counted");
  expect(config_store_lookup(&out, 1000u, &value) == 1 && value == 333u,
         "last value for virtual address 1000 wins");
  expect(config_store_lookup(&out, 1001u, &value) == 1 && value == 222u,
         "value for virtual address 1001 is read in data->virt order");
  expect(config_store_lookup(&out, 1002u, &value) == 0, "absent virtual address is not found");

  /* Full 511-slot page, last slot at 2044/2046. */
  backend_reset(&backend);
  page_all_ff(0);
  page_all_ff(1);
  put16(0, 0u, 0x0000u);
  for (int i = 0; i < 511; i++) {
    put_slot(0, i, (uint16_t)(100u + i), (i & 1) ? 1001u : 1000u);
  }
  out = inspect_pages(&backend, allowed_two, 2);
  expect(out.pages[0].state == CONFIG_PAGE_VALID && out.pages[0].occupied_slots == 511,
         "all 511 four-byte slots are recognised");
  expect(config_store_lookup(&out, 1001u, &value) == 1 && value == 609u,
         "last slot at the end of the page is read");

  /* Padding half-word at offset 2 must remain erased. */
  backend_reset(&backend);
  page_all_ff(0);
  page_all_ff(1);
  put16(0, 0u, 0x0000u);
  put16(0, 2u, 0x1234u);
  put_slot(0, 0, 1u, 1000u);
  out = inspect_pages(&backend, allowed_two, 2);
  expect(out.pages[0].state == CONFIG_PAGE_DIRTY_TAIL,
         "non-erased header padding is rejected as a dirty tail");
}

static void test_audit_reproduction_states(void) {
  /* Audit section 4: 511 slots alternating 1000/1001 with 123, then a write
   * of 456 to 1001 needs a page transfer. Build the states observed after
   * 0/1/2 injected erase failures and check the read-only inspector. */
  const uint16_t allowed[] = { 1000u, 1001u };
  for (int reverse = 0; reverse < 2; reverse++) {
    fake_backend_t backend;
    config_inspection_t out;
    int valid = reverse ? 1 : 0;
    int erased = reverse ? 0 : 1;
    uint8_t before[2][PAGE_BYTES];
    uint16_t v1000 = 0, v1001 = 0;

    /* 0/1 failure final state: one VALID page with 123 and 456, one erased. */
    backend_reset(&backend);
    page_all_ff(0);
    page_all_ff(1);
    put16(valid, 0u, 0x0000u);
    put_slot(valid, 0, 456u, 1001u);
    put_slot(valid, 1, 123u, 1000u);
    memcpy(before[0], pages[0], PAGE_BYTES);
    memcpy(before[1], pages[1], PAGE_BYTES);
    out = inspect_pages(&backend, allowed, 2);
    expect(out.status == CONFIG_INSPECT_LEGACY_CANDIDATE && out.valid_page == valid,
           "audit 0/1 failure: one VALID page is a candidate");
    expect(config_store_lookup(&out, 1000u, &v1000) == 1 && v1000 == 123u &&
           config_store_lookup(&out, 1001u, &v1001) == 1 && v1001 == 456u,
           "audit 0/1 failure: values 123 and 456 are readable");
    expect(memcmp(before[0], pages[0], PAGE_BYTES) == 0 &&
           memcmp(before[1], pages[1], PAGE_BYTES) == 0,
           "audit 0/1 failure: inspection changes no byte");

    /* First EE_Init after a failed source erase leaves the source VALID and
     * the new page VALID: two VALID pages must never be formatted or chosen. */
    backend_reset(&backend);
    page_all_ff(0);
    page_all_ff(1);
    put16(0, 0u, 0x0000u);
    for (int i = 0; i < 511; i++) put_slot(0, i, 123u, (i & 1) ? 1001u : 1000u);
    put16(1, 0u, 0x0000u);
    put_slot(1, 0, 456u, 1001u);
    put_slot(1, 1, 123u, 1000u);
    memcpy(before[0], pages[0], PAGE_BYTES);
    memcpy(before[1], pages[1], PAGE_BYTES);
    out = inspect_pages(&backend, allowed, 2);
    expect(out.status == CONFIG_INSPECT_AMBIGUOUS &&
           out.pages[0].state == CONFIG_PAGE_VALID && out.pages[1].state == CONFIG_PAGE_VALID,
           "audit 2 failures: VALID/VALID is refused as ambiguous");
    expect(memcmp(before[0], pages[0], PAGE_BYTES) == 0 &&
           memcmp(before[1], pages[1], PAGE_BYTES) == 0,
           "audit 2 failures: both pages stay byte-for-byte untouched");

    /* Between the failed transfer and the next startup: VALID/RECEIVE. */
    backend_reset(&backend);
    page_all_ff(0);
    page_all_ff(1);
    put16(erased, 0u, 0xEEEEu);
    put16(valid, 0u, 0x0000u);
    put_slot(valid, 0, 123u, 1000u);
    out = inspect_pages(&backend, allowed, 2);
    expect(out.status == CONFIG_INSPECT_AMBIGUOUS && out.pages[erased].state == CONFIG_PAGE_RECEIVE,
           "unfinished RECEIVE page is never completed or formatted");
  }
}

static void test_midpage_read_error(void) {
  fake_backend_t backend;
  config_inspection_t out;
  /* Error after a valid header and first slot data: the page must still be
   * READ_ERROR, and the other page must still be fully classified. */
  backend_reset(&backend);
  build_page(0, T_VALID);
  build_page(1, T_ERASED);
  backend.fail[0] = 1;
  backend.fail_offset = 6u;          /* virtual-address half-word of slot 0 */
  out = inspect_pages(&backend, allowed_two, 2);
  expect(out.pages[0].state == CONFIG_PAGE_READ_ERROR &&
         out.pages[1].state == CONFIG_PAGE_ERASED &&
         out.status == CONFIG_INSPECT_AMBIGUOUS,
         "mid-page read error is not masked by a valid header");

  /* Error on the last half-word of the page. */
  backend_reset(&backend);
  build_page(0, T_VALID);
  build_page(1, T_ERASED);
  backend.fail[0] = 1;
  backend.fail_offset = PAGE_BYTES - 2u;
  out = inspect_pages(&backend, allowed_two, 2);
  expect(out.pages[0].state == CONFIG_PAGE_READ_ERROR &&
         out.pages[1].state == CONFIG_PAGE_ERASED &&
         out.status == CONFIG_INSPECT_AMBIGUOUS,
         "read error at the last half-word is detected");
  expect(backend.reads >= (int)(PAGE_BYTES / 2u),
         "other page is read after a late-page read error");
}

int main(void) {
  test_all_state_combinations();
  test_valid_page_contents();
  test_audit_reproduction_states();
  test_midpage_read_error();

  printf(failures ? "config inspector: %d failure(s)\n" : "config inspector: all tests passed\n", failures);
  return failures ? 1 : 0;
}
