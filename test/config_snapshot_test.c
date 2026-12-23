/*
 * Host tests for the read-only CFG4 snapshot parser/selector used by the
 * firmware ARM gate. No writer is present in production; the fixture builds
 * canonical page images locally.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

#include "config_snapshot.h"
#include "config_snapshot_fixture.h"

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

static uint8_t page_a[CONFIG_SNAPSHOT_PAGE_BYTES];
static uint8_t page_b[CONFIG_SNAPSHOT_PAGE_BYTES];
static config_snapshot_page_t parsed_a;
static config_snapshot_page_t parsed_b;

int main(void) {
  const uint8_t crc_vector[] = "123456789";
  expect(config_snapshot_crc32(crc_vector, 9u) == 0xCBF43926u,
         "CRC32 IEEE test vector");
  expect(config_snapshot_payload_len(CONFIG_SNAPSHOT_SCHEMA_USART, 1u) == 24u,
         "single-input payload length");
  expect(config_snapshot_payload_len(CONFIG_SNAPSHOT_SCHEMA_USART, 2u) == 38u,
         "dual-input payload length");
  expect(config_snapshot_payload_len(2u, 1u) == 0u, "unknown schema rejected");
  expect(config_snapshot_payload_len(CONFIG_SNAPSHOT_SCHEMA_USART, 0u) == 0u,
         "zero inputs rejected");
  expect(config_snapshot_payload_len(CONFIG_SNAPSHOT_SCHEMA_USART, 3u) == 0u,
         "too many inputs rejected");

  config_binding_t binding;
  config_snapshot_rules_t rules;
  config_logical_t logical;
  fx_binding(&binding, 0);
  fx_rules(&rules, &binding, 1u);
  fx_logical(&logical, 1u, 1u, 4000, 8000);
  expect(config_snapshot_validate(&logical, &binding, &rules) == 1,
         "valid logical snapshot accepted");

  config_logical_t bad = logical;
  bad.generation = 0u;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "generation 0 rejected");
  bad = logical; bad.i_max_left = 0;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "zero current limit rejected");
  bad = logical; bad.i_max_right = rules.i_max_limit + 1;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "current limit above board limit rejected");
  bad = logical; bad.n_max_left = rules.n_max_limit + 1;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "speed limit above board limit rejected");
  bad = logical; bad.input_typ[0][0] = 4u;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "unknown input type rejected");
  bad = logical; bad.input_min[0][0] = 1000; bad.input_max[0][0] = 1000;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "min >= max rejected");
  bad = logical; bad.input_mid[0][1] = 1000;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "mid outside min..max rejected");
  bad = logical; bad.input_count = 2u;
  expect(config_snapshot_validate(&bad, &binding, &rules) == 0,
         "input count mismatch rejected");
  config_binding_t other = binding;
  other.uid[0] ^= 0xFFu;
  expect(config_snapshot_validate(&logical, &other, &rules) == 0,
         "binding mismatch rejected");

  memset(page_a, 0xFF, sizeof(page_a));
  config_snapshot_inspect_page(page_a, &rules, &parsed_a);
  expect(parsed_a.state == CONFIG_SNAP_PAGE_ERASED && parsed_a.error == CONFIG_SNAP_OK,
         "erased page detected");

  uint16_t total = fx_encode_page(&logical, &binding, &rules, page_a, sizeof(page_a));
  expect(total == 74u, "single-input page total length");
  config_snapshot_inspect_page(page_a, &rules, &parsed_a);
  expect(parsed_a.state == CONFIG_SNAP_PAGE_VALID && parsed_a.error == CONFIG_SNAP_OK,
         "valid single-input page accepted");
  expect(parsed_a.generation == 1u && parsed_a.total_len == 74u &&
         parsed_a.commit_offset == 72u,
         "valid page metadata decoded");
  expect(parsed_a.logical.input_count == 1u &&
         parsed_a.logical.i_max_left == 4000 &&
         parsed_a.logical.i_max_right == 4000 &&
         parsed_a.logical.n_max_left == 8000 &&
         parsed_a.logical.n_max_right == 8000 &&
         parsed_a.logical.input_typ[0][0] == 2u &&
         parsed_a.logical.input_min[0][1] == -1000 &&
         parsed_a.logical.input_max[0][1] == 1000,
         "valid page payload decoded");

  config_logical_t dual;
  fx_logical(&dual, 2u, 2u, 4200, 8100);
  fx_rules(&rules, &binding, 2u);
  total = fx_encode_page(&dual, &binding, &rules, page_b, sizeof(page_b));
  expect(total == 88u, "dual-input page total length");
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_VALID &&
         parsed_b.logical.input_count == 2u &&
         parsed_b.logical.i_max_left == 4200,
         "valid dual-input page accepted");

  /* Restore single-input rules for the corruption cases. */
  fx_rules(&rules, &binding, 1u);
  memcpy(page_b, page_a, sizeof(page_b));
  page_b[0] ^= 0xFFu;
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_CORRUPT &&
         parsed_b.error == CONFIG_SNAP_ERR_MAGIC,
         "bad magic rejected as corrupt");

  memcpy(page_b, page_a, sizeof(page_b));
  page_b[44] ^= 0x01u;
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_CORRUPT &&
         parsed_b.error == CONFIG_SNAP_ERR_HEADER,
         "header CRC mismatch rejected");

  config_binding_t wrong = binding;
  wrong.uid[11] ^= 0x01u;
  fx_encode_page(&logical, &wrong, &rules, page_b, sizeof(page_b));
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_CORRUPT &&
         parsed_b.error == CONFIG_SNAP_ERR_BINDING,
         "binding mismatch rejected");

  memcpy(page_b, page_a, sizeof(page_b));
  page_b[74] = 0x00u;
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_CORRUPT &&
         parsed_b.error == CONFIG_SNAP_ERR_LENGTH,
         "non-FF trailing page byte rejected");

  memcpy(page_b, page_a, sizeof(page_b));
  page_b[CONFIG_SNAPSHOT_HEADER_SIZE + 2u] ^= 0x01u;
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_CORRUPT &&
         parsed_b.error == CONFIG_SNAP_ERR_CRC,
         "payload CRC mismatch rejected");

  memcpy(page_b, page_a, sizeof(page_b));
  page_b[72] = 0xFFu;
  page_b[73] = 0xFFu;
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_INCOMPLETE &&
         parsed_b.error == CONFIG_SNAP_ERR_COMMIT,
         "missing commit marker is incomplete");

  config_logical_t invalid_logical = logical;
  invalid_logical.i_max_left = 0;
  fx_encode_page(&invalid_logical, &binding, &rules, page_b, sizeof(page_b));
  config_snapshot_inspect_page(page_b, &rules, &parsed_b);
  expect(parsed_b.state == CONFIG_SNAP_PAGE_CORRUPT &&
         parsed_b.error == CONFIG_SNAP_ERR_PAYLOAD,
         "invalid payload rejected");

  /* Selection policy: two pages, one active snapshot. */
  config_snapshot_page_t pages[2];
  config_selection_t sel;
  memset(page_a, 0xFF, sizeof(page_a));
  memset(page_b, 0xFF, sizeof(page_b));
  config_snapshot_inspect_page(page_a, &rules, &pages[0]);
  config_snapshot_inspect_page(page_b, &rules, &pages[1]);
  expect(config_snapshot_select(pages, &rules, &sel) == CONFIG_SELECT_EMPTY,
         "both erased selects EMPTY");

  fx_encode_page(&logical, &binding, &rules, page_a, sizeof(page_a));
  config_snapshot_inspect_page(page_a, &rules, &pages[0]);
  expect(config_snapshot_select(pages, &rules, &sel) == CONFIG_SELECT_VALID &&
         sel.active_page == 0 && sel.active.generation == 1u &&
         sel.active.i_max_left == 4000,
         "valid page 0 with erased page 1 selects page 0");

  memset(page_a, 0xFF, sizeof(page_a));
  fx_encode_page(&logical, &binding, &rules, page_b, sizeof(page_b));
  config_snapshot_inspect_page(page_a, &rules, &pages[0]);
  config_snapshot_inspect_page(page_b, &rules, &pages[1]);
  expect(config_snapshot_select(pages, &rules, &sel) == CONFIG_SELECT_VALID &&
         sel.active_page == 1,
         "valid page 1 with erased page 0 selects page 1");

  config_logical_t gen2 = logical;
  gen2.generation = 2u; gen2.i_max_left = 4100; gen2.i_max_right = 4100;
  fx_encode_page(&logical, &binding, &rules, page_a, sizeof(page_a));
  fx_encode_page(&gen2, &binding, &rules, page_b, sizeof(page_b));
  config_snapshot_inspect_page(page_a, &rules, &pages[0]);
  config_snapshot_inspect_page(page_b, &rules, &pages[1]);
  expect(config_snapshot_select(pages, &rules, &sel) == CONFIG_SELECT_VALID &&
         sel.active_page == 1 && sel.active.generation == 2u &&
         sel.active.i_max_left == 4100,
         "consecutive generations select the newer page");

  config_logical_t gen3 = gen2;
  gen3.generation = 3u;
  fx_encode_page(&gen3, &binding, &rules, page_b, sizeof(page_b));
  config_snapshot_inspect_page(page_b, &rules, &pages[1]);
  expect(config_snapshot_select(pages, &rules, &sel) == CONFIG_SELECT_INVALID &&
         sel.active_page == -1,
         "generation gap invalidates both pages");

  memcpy(page_b, page_a, sizeof(page_b));
  fx_encode_page(&gen2, &binding, &rules, page_b, sizeof(page_b));
  page_b[72] = 0xFFu; page_b[73] = 0xFFu;   /* incomplete commit */
  config_snapshot_inspect_page(page_b, &rules, &pages[1]);
  expect(pages[1].state == CONFIG_SNAP_PAGE_INCOMPLETE, "fixture is incomplete");
  expect(config_snapshot_select(pages, &rules, &sel) == CONFIG_SELECT_INTERRUPTED &&
         sel.active_page == 0 && sel.active.generation == 1u,
         "valid page plus incomplete page selects INTERRUPTED");

  memcpy(page_b, page_a, sizeof(page_b));
  page_b[0] ^= 0xFFu;
  config_snapshot_inspect_page(page_b, &rules, &pages[1]);
  expect(config_snapshot_select(pages, &rules, &sel) == CONFIG_SELECT_INVALID &&
         sel.active_page == -1,
         "valid page plus corrupt page is INVALID");

  printf(failures ? "config_snapshot: %d failure(s)\n"
                  : "config_snapshot: all tests passed\n", failures);
  return failures ? 1 : 0;
}
