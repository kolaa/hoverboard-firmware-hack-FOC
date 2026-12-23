/*
 * B4 host tests: canonical snapshot codec, independent oracle, atomic writer,
 * migration and failure injection using the ARM-12.2 flash model backend.
 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "config_snapshot.h"
#include "flash_model.h"

static int failures;
static void expect(int cond, const char *what) {
  if (!cond) { printf("FAIL: %s\n", what); failures++; }
  else { printf("ok:   %s\n", what); }
}

/* Independent reference codec (does not call production functions). */
static uint32_t oracle_crc32(const uint8_t *data, size_t length) {
  uint32_t crc = 0xFFFFFFFFu;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
  }
  return ~crc;
}

static void oput16(uint8_t *p, uint16_t v) {
  p[0] = (uint8_t)(v & 0xFFu);
  p[1] = (uint8_t)(v >> 8);
}

static void oput32(uint8_t *p, uint32_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
  p[2] = (uint8_t)(v >> 16);
  p[3] = (uint8_t)(v >> 24);
}

static const config_binding_t binding = {
  .profile_id = 1u,
  .board_variant = 0u,
  .variant_code = CONFIG_VARIANT_CODE_USART,
  .schema_id = CONFIG_SNAPSHOT_SCHEMA_USART,
  .uid = { 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B }
};

static config_snapshot_rules_t rules_default(void) {
  config_snapshot_rules_t r;
  memset(&r, 0, sizeof(r));
  r.binding = binding;
  r.input_count = 1u;
  r.i_max_limit = 12000;
  r.n_max_limit = 16000;
  r.input_min[0] = -1000;
  r.input_max[0] = 1000;
  r.input_min[1] = -1000;
  r.input_max[1] = 1000;
  r.transpotter_min_cm = 20u;
  r.transpotter_max_cm = 260u;
  return r;
}

static config_logical_t logical_default(uint32_t generation) {
  config_logical_t l;
  memset(&l, 0, sizeof(l));
  l.generation = generation;
  l.schema_id = CONFIG_SNAPSHOT_SCHEMA_USART;
  l.input_count = 1u;
  l.i_max_left = 12000;
  l.i_max_right = 12000;
  l.n_max_left = 16000;
  l.n_max_right = 16000;
  l.input_typ[0][0] = 2u;
  l.input_min[0][0] = -1000;
  l.input_mid[0][0] = 0;
  l.input_max[0][0] = 1000;
  l.input_typ[0][1] = 1u;
  l.input_min[0][1] = -500;
  l.input_mid[0][1] = 0;
  l.input_max[0][1] = 500;
  return l;
}

static uint16_t oracle_encode(const config_logical_t *l, const config_binding_t *b,
                              uint8_t out[CONFIG_SNAPSHOT_PAGE_BYTES], uint16_t commit) {
  memset(out, 0xFF, CONFIG_SNAPSHOT_PAGE_BYTES);
  uint16_t payload_len = 10u + 14u * l->input_count;
  uint16_t total_len = (uint16_t)(48u + payload_len + 2u);
  oput32(out + 0, CONFIG_SNAPSHOT_MAGIC);
  oput16(out + 4, CONFIG_SNAPSHOT_VERSION);
  oput16(out + 6, total_len);
  oput16(out + 8, b->profile_id);
  oput16(out + 10, b->board_variant);
  oput16(out + 12, b->variant_code);
  oput16(out + 14, b->schema_id);
  oput32(out + 16, l->generation);
  memcpy(out + 20, b->uid, 12u);
  oput16(out + 32, payload_len);
  oput16(out + 34, 0u);
  oput32(out + 40, 0u);
  uint8_t *p = out + 48;
  oput16(p + 0, (uint16_t)l->i_max_left);
  oput16(p + 2, (uint16_t)l->i_max_right);
  oput16(p + 4, (uint16_t)l->n_max_left);
  oput16(p + 6, (uint16_t)l->n_max_right);
  p[8] = l->input_count;
  p[9] = 0u;
  for (uint8_t i = 0; i < l->input_count; i++) {
    uint8_t *q = p + 10u + 14u * i;
    q[0] = l->input_typ[i][0];
    q[1] = l->input_typ[i][1];
    oput16(q + 2, (uint16_t)l->input_min[i][0]);
    oput16(q + 4, (uint16_t)l->input_mid[i][0]);
    oput16(q + 6, (uint16_t)l->input_max[i][0]);
    oput16(q + 8, (uint16_t)l->input_min[i][1]);
    oput16(q + 10, (uint16_t)l->input_mid[i][1]);
    oput16(q + 12, (uint16_t)l->input_max[i][1]);
  }
  oput32(out + 36, oracle_crc32(p, payload_len));
  oput32(out + 44, oracle_crc32(out, 44u));
  oput16(out + 48u + payload_len, commit);
  return total_len;
}

/* ---- ARM-12.2 flash model backend wrapper ---------------------------- */

typedef struct {
  flash_t flash;
  int unlock_count;
  int lock_count;
  int unlock_fail;
  int power_ok;
  int op_count;
  int power_fail_after_ops;
  uint32_t now_ms;
  uint32_t op_cost_ms;
  int saw_commit;
  int fail_read_after_commit;
  int corrupt_read_after_commit;
} test_io_t;

static config_io_result_t io_read(void *ctx, uint8_t page, uint16_t offset, uint8_t *out, uint16_t length) {
  test_io_t *t = (test_io_t *)ctx;
  if (t->saw_commit && t->fail_read_after_commit) return CONFIG_IO_ERROR;
  flash_result_t r = flash_read(&t->flash, page, offset, length, out);
  if (r != FLASH_OK) return CONFIG_IO_ERROR;
  if (t->saw_commit && t->corrupt_read_after_commit && length > 0 && offset == 0u) {
    out[0] ^= 0x01u;
  }
  return CONFIG_IO_OK;
}

static config_io_result_t io_program16(void *ctx, uint8_t page, uint16_t offset, uint16_t value) {
  test_io_t *t = (test_io_t *)ctx;
  if (t->power_fail_after_ops > 0 && t->op_count >= t->power_fail_after_ops) {
    t->power_ok = 0;
    return CONFIG_IO_POWER_LOST;
  }
  if (!t->power_ok) return CONFIG_IO_POWER_LOST;
  flash_result_t r = flash_program16(&t->flash, page, offset, value);
  t->op_count++;
  t->now_ms += t->op_cost_ms;
  if (r != FLASH_OK) return CONFIG_IO_ERROR;
  if (value == CONFIG_SNAPSHOT_COMMIT) t->saw_commit = 1;
  return CONFIG_IO_OK;
}

static config_io_result_t io_erase(void *ctx, uint8_t page) {
  test_io_t *t = (test_io_t *)ctx;
  if (t->power_fail_after_ops > 0 && t->op_count >= t->power_fail_after_ops) {
    t->power_ok = 0;
    return CONFIG_IO_POWER_LOST;
  }
  if (!t->power_ok) return CONFIG_IO_POWER_LOST;
  flash_result_t r = flash_erase_page(&t->flash, page);
  t->op_count++;
  t->now_ms += t->op_cost_ms;
  return (r == FLASH_OK) ? CONFIG_IO_OK : CONFIG_IO_ERROR;
}

static config_io_result_t io_unlock(void *ctx) {
  test_io_t *t = (test_io_t *)ctx;
  t->unlock_count++;
  return t->unlock_fail ? CONFIG_IO_ERROR : CONFIG_IO_OK;
}

static void io_lock(void *ctx) {
  test_io_t *t = (test_io_t *)ctx;
  t->lock_count++;
}

static int io_power_ok(void *ctx) { return ((test_io_t *)ctx)->power_ok; }
static uint32_t io_now_ms(void *ctx) { return ((test_io_t *)ctx)->now_ms; }

static config_flash_backend_t io_backend(test_io_t *t) {
  config_flash_backend_t b;
  b.ctx = t;
  b.read = io_read;
  b.program16 = io_program16;
  b.erase_page = io_erase;
  b.unlock = io_unlock;
  b.lock = io_lock;
  b.power_ok = io_power_ok;
  b.now_ms = io_now_ms;
  return b;
}

static void io_init(test_io_t *t) {
  memset(t, 0, sizeof(*t));
  flash_init(&t->flash, 0xFF);
  memset(t->flash.pages[2], 0xA5, FLASH_PAGE_SIZE);
  memset(t->flash.pages[3], 0x5A, FLASH_PAGE_SIZE);
  t->power_ok = 1;
}

static int neighbors_ok(const test_io_t *t) {
  for (int i = 0; i < FLASH_PAGE_SIZE; i++) {
    if (t->flash.pages[2][i] != 0xA5u || t->flash.pages[3][i] != 0x5Au) return 0;
  }
  return 1;
}

static void install_page(test_io_t *t, int page, const uint8_t image[CONFIG_SNAPSHOT_PAGE_BYTES]) {
  memcpy(t->flash.pages[page], image, CONFIG_SNAPSHOT_PAGE_BYTES);
}

static config_save_permissions_t perms_ok(void) {
  config_save_permissions_t p;
  memset(&p, 0, sizeof(p));
  p.explicit_command = 1;
  p.power_stable = 1;
  p.disarmed = 1;
  p.hardware_inhibited = 1;
  p.control_stopped = 1;
  p.flash_exclusive = 1;
  return p;
}

static int page_is_ff(const test_io_t *t, int page) {
  for (int i = 0; i < FLASH_PAGE_SIZE; i++) if (t->flash.pages[page][i] != 0xFFu) return 0;
  return 1;
}

static void test_codec_and_parser(void) {
  config_snapshot_rules_t r = rules_default();
  config_logical_t l = logical_default(7u);
  uint8_t prod[CONFIG_SNAPSHOT_PAGE_BYTES], ref[CONFIG_SNAPSHOT_PAGE_BYTES];
  expect(config_snapshot_crc32((const uint8_t *)"123456789", 9) == 0xCBF43926u,
         "CRC32 matches the standard check vector");
  uint16_t n_prod = config_snapshot_encode(&l, &binding, &r, CONFIG_SNAPSHOT_COMMIT, prod, sizeof(prod));
  uint16_t n_ref = oracle_encode(&l, &binding, ref, CONFIG_SNAPSHOT_COMMIT);
  expect(n_prod == n_ref && n_prod == 74u, "schema1 single-input snapshot length is canonical (74)");
  expect(memcmp(prod, ref, CONFIG_SNAPSHOT_PAGE_BYTES) == 0,
         "production encoder matches the independent oracle byte-for-byte");
  expect(prod[0] == 'C' && prod[1] == 'F' && prod[2] == 'G' && prod[3] == '4',
         "magic bytes are outside the legacy header set");
  expect((uint16_t)(prod[6] | (prod[7] << 8)) == 74u, "total_len is little-endian at offset 6");
  expect((uint32_t)(prod[16] | (prod[17] << 8) | (prod[18] << 16) | (prod[19] << 24)) == 7u,
         "generation is little-endian at offset 16");
  expect(prod[72] == 0x5Au && prod[73] == 0xA5u, "commit16 0xA55A is the last snapshot half-word");

  config_snapshot_page_t p;
  config_snapshot_inspect_page(prod, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_VALID && p.generation == 7u && p.total_len == 74u,
         "canonical snapshot parses as VALID");
  expect(p.logical.i_max_left == 12000 && p.logical.input_min[0][0] == -1000 &&
         p.logical.input_max[0][1] == 500, "payload fields round-trip through the codec");

  /* Dual input schema1 and Transpotter schema2. */
  l.input_count = 2u;
  l.input_typ[1][0] = 2u; l.input_min[1][0] = -1000; l.input_mid[1][0] = 0; l.input_max[1][0] = 1000;
  l.input_typ[1][1] = 1u; l.input_min[1][1] = -500; l.input_mid[1][1] = 0; l.input_max[1][1] = 500;
  r.input_count = 2u;
  n_prod = config_snapshot_encode(&l, &binding, &r, CONFIG_SNAPSHOT_COMMIT, prod, sizeof(prod));
  n_ref = oracle_encode(&l, &binding, ref, CONFIG_SNAPSHOT_COMMIT);
  expect(n_prod == 88u && n_prod == n_ref && memcmp(prod, ref, CONFIG_SNAPSHOT_PAGE_BYTES) == 0,
         "schema1 dual-input snapshot length is canonical (88)");
  config_snapshot_inspect_page(prod, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_VALID && p.logical.input_count == 2u,
         "dual-input snapshot parses as VALID");

  config_binding_t tb = binding;
  tb.variant_code = CONFIG_VARIANT_CODE_TRANSPOTTER;
  tb.schema_id = CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER;
  config_snapshot_rules_t tr = rules_default();
  tr.binding = tb;
  tr.input_count = 0u;
  config_logical_t tl;
  memset(&tl, 0, sizeof(tl));
  tl.generation = 1u;
  tl.schema_id = CONFIG_SNAPSHOT_SCHEMA_TRANSPOTTER;
  tl.transpotter_distance_mm = 1000u;
  uint8_t tp[CONFIG_SNAPSHOT_PAGE_BYTES], tref[CONFIG_SNAPSHOT_PAGE_BYTES];
  n_prod = config_snapshot_encode(&tl, &tb, &tr, CONFIG_SNAPSHOT_COMMIT, tp, sizeof(tp));
  n_ref = 48u + 2u + 2u;
  memset(tref, 0xFF, sizeof(tref));
  oput32(tref + 0, CONFIG_SNAPSHOT_MAGIC);
  oput16(tref + 4, CONFIG_SNAPSHOT_VERSION);
  oput16(tref + 6, n_ref);
  oput16(tref + 8, tb.profile_id);
  oput16(tref + 10, tb.board_variant);
  oput16(tref + 12, tb.variant_code);
  oput16(tref + 14, tb.schema_id);
  oput32(tref + 16, 1u);
  memcpy(tref + 20, tb.uid, 12u);
  oput16(tref + 32, 2u);
  oput16(tref + 34, 0u);
  oput32(tref + 40, 0u);
  oput16(tref + 48, 1000u);
  oput32(tref + 36, oracle_crc32(tref + 48, 2u));
  oput32(tref + 44, oracle_crc32(tref, 44u));
  oput16(tref + 50, CONFIG_SNAPSHOT_COMMIT);
  expect(n_prod == 52u && memcmp(tp, tref, CONFIG_SNAPSHOT_PAGE_BYTES) == 0,
         "Transpotter schema2 golden snapshot is canonical (52)");
  config_snapshot_inspect_page(tp, &tr, &p);
  expect(p.state == CONFIG_SNAP_PAGE_VALID && p.logical.transpotter_distance_mm == 1000u,
         "Transpotter schema2 parses as VALID");

  /* Negative parser cases. */
  memcpy(prod, ref, sizeof(prod));
  config_snapshot_inspect_page(prod, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_VALID, "reference image is valid before mutations");

  uint8_t bad[CONFIG_SNAPSHOT_PAGE_BYTES];
  memcpy(bad, prod, sizeof(bad)); bad[0] = 0x00u;
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_CORRUPT, "bad magic is rejected");

  memcpy(bad, prod, sizeof(bad)); bad[4] = 2u;
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_CORRUPT, "bad version is rejected");

  memcpy(bad, prod, sizeof(bad)); bad[49] ^= 0x01u;
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_CORRUPT && p.error == CONFIG_SNAP_ERR_CRC,
         "payload CRC mismatch is rejected");

  memcpy(bad, prod, sizeof(bad)); bad[46] ^= 0x01u;
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_CORRUPT && p.error == CONFIG_SNAP_ERR_HEADER,
         "header CRC mismatch is rejected");

  memcpy(bad, prod, sizeof(bad)); bad[8] ^= 0x01u; bad[44] ^= 0x01u;
  /* Recompute header CRC with the wrong profile to reach binding check. */
  oput32(bad + 44, oracle_crc32(bad, 44u));
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_CORRUPT && p.error == CONFIG_SNAP_ERR_BINDING,
         "foreign profile/UID binding is rejected");

  memcpy(bad, prod, sizeof(bad)); bad[6] = 0u; oput32(bad + 44, oracle_crc32(bad, 44u));
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_CORRUPT && p.error == CONFIG_SNAP_ERR_LENGTH,
         "non-canonical length is rejected");

  memcpy(bad, prod, sizeof(bad)); bad[88] = 0u; /* after total_len 88 */
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_CORRUPT && p.error == CONFIG_SNAP_ERR_LENGTH,
         "dirty trailing page area is rejected");

  memcpy(bad, prod, sizeof(bad)); bad[86] = 0xFFu; bad[87] = 0xFFu;
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_INCOMPLETE && p.error == CONFIG_SNAP_ERR_COMMIT,
         "missing commit is INCOMPLETE, not a valid snapshot");

  memcpy(bad, prod, sizeof(bad)); bad[86] = 0x5Au; bad[87] = 0x00u;
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_INCOMPLETE, "partial commit is INCOMPLETE");

  memset(bad, 0xFF, sizeof(bad));
  oput16(bad, (uint16_t)CONFIG_SNAPSHOT_MAGIC);
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_INCOMPLETE, "partial magic/header is INCOMPLETE");

  memset(bad, 0xFF, sizeof(bad));
  config_snapshot_inspect_page(bad, &r, &p);
  expect(p.state == CONFIG_SNAP_PAGE_ERASED, "all-FF page is ERASED");

  config_logical_t gl = logical_default(0u);
  expect(config_snapshot_encode(&gl, &binding, &r, CONFIG_SNAPSHOT_COMMIT, prod, sizeof(prod)) == 0u,
         "generation 0 is refused by the encoder");
}

static void test_selection(void) {
  config_snapshot_rules_t r = rules_default();
  config_snapshot_page_t pages[2];
  config_selection_t sel;
  uint8_t img1[CONFIG_SNAPSHOT_PAGE_BYTES], img2[CONFIG_SNAPSHOT_PAGE_BYTES];
  config_logical_t l1 = logical_default(1u), l2 = logical_default(2u);
  oracle_encode(&l1, &binding, img1, CONFIG_SNAPSHOT_COMMIT);
  oracle_encode(&l2, &binding, img2, CONFIG_SNAPSHOT_COMMIT);

  config_snapshot_inspect_page(img1, &r, &pages[0]);
  config_snapshot_inspect_page(img2, &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_VALID &&
         sel.active_page == 1 && sel.active.generation == 2u,
         "adjacent generations select the newer page (page1)");
  config_snapshot_inspect_page(img2, &r, &pages[0]);
  config_snapshot_inspect_page(img1, &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_VALID &&
         sel.active_page == 0 && sel.active.generation == 2u,
         "adjacent generations select the newer page (page0)");

  config_logical_t l3 = logical_default(3u);
  uint8_t img3[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&l3, &binding, img3, CONFIG_SNAPSHOT_COMMIT);
  config_snapshot_inspect_page(img1, &r, &pages[0]);
  config_snapshot_inspect_page(img3, &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_INVALID,
         "generation gap is invalid");
  config_snapshot_inspect_page(img1, &r, &pages[0]);
  config_snapshot_inspect_page(img1, &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_INVALID,
         "equal generations are invalid");

  uint8_t empty[CONFIG_SNAPSHOT_PAGE_BYTES];
  memset(empty, 0xFF, sizeof(empty));
  config_snapshot_inspect_page(img1, &r, &pages[0]);
  config_snapshot_inspect_page(empty, &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_VALID && sel.active_page == 0,
         "one valid page and one erased page select the valid page");
  config_snapshot_inspect_page(empty, &r, &pages[0]);
  config_snapshot_inspect_page(empty, &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_EMPTY,
         "two erased pages are EMPTY");

  uint8_t incomplete[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&l2, &binding, incomplete, 0xFFFFu);
  config_snapshot_inspect_page(img1, &r, &pages[0]);
  config_snapshot_inspect_page(incomplete, &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_INTERRUPTED &&
         sel.active_page == 0 && sel.active.generation == 1u,
         "valid + incomplete preserves previous and reports interrupted save");
}

static void test_permissions_and_no_change(void) {
  test_io_t t;
  config_snapshot_rules_t r = rules_default();
  config_logical_t l1 = logical_default(1u), l2 = logical_default(2u);
  l2.i_max_left = l2.i_max_right = 10000;
  uint8_t img1[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&l1, &binding, img1, CONFIG_SNAPSHOT_COMMIT);

  for (int bit = 0; bit < 6; bit++) {
    io_init(&t);
    install_page(&t, 0, img1);
    config_save_permissions_t p = perms_ok();
    if (bit == 0) p.explicit_command = 0;
    if (bit == 1) p.power_stable = 0;
    if (bit == 2) p.disarmed = 0;
    if (bit == 3) p.hardware_inhibited = 0;
    if (bit == 4) p.control_stopped = 0;
    if (bit == 5) p.flash_exclusive = 0;
    config_flash_backend_t b = io_backend(&t);
    config_save_report_t rep;
    config_save_result_t res = config_snapshot_save(&b, &r, &l2, &p, &rep);
    expect(res == CONFIG_SAVE_REFUSED && t.unlock_count == 0 && t.op_count == 0 &&
           t.lock_count == 0, "missing save permission refuses with zero writes");
  }

  io_init(&t);
  install_page(&t, 0, img1);
  config_save_permissions_t p = perms_ok();
  config_flash_backend_t b = io_backend(&t);
  config_save_report_t rep;
  config_logical_t same = l1;
  expect(config_snapshot_save(&b, &r, &same, &p, &rep) == CONFIG_SAVE_NO_CHANGE &&
         t.unlock_count == 0 && t.op_count == 0,
         "unchanged configuration performs no write/unlock");
  expect(rep.source_page == 0u && rep.target_page == 1u, "no-change reports the current pages");
}

static void test_positive_transaction(void) {
  test_io_t t;
  io_init(&t);
  config_snapshot_rules_t r = rules_default();
  config_logical_t l1 = logical_default(1u), l2 = logical_default(2u), l3 = logical_default(3u);
  l2.i_max_left = l2.i_max_right = 11000;
  l3.n_max_left = l3.n_max_right = 15000;
  config_save_permissions_t p = perms_ok();
  p.service_mode = 1;
  config_flash_backend_t b = io_backend(&t);
  config_save_report_t rep;

  /* Provision empty pages explicitly in service mode: generation 1 on page0. */
  l1.generation = 1u;
  expect(config_snapshot_save(&b, &r, &l1, &p, &rep) == CONFIG_SAVE_OK &&
         rep.target_page == 0u && rep.generation == 1u && rep.erase_count == 0u &&
         rep.committed == 1u, "empty-page service provisioning writes generation 1");
  expect(t.unlock_count == 1 && t.lock_count == 1 && neighbors_ok(&t),
         "provisioning unlocks/locks once and leaves neighboring pages untouched");
  config_snapshot_page_t pg;
  config_snapshot_inspect_page(t.flash.pages[0], &r, &pg);
  expect(pg.state == CONFIG_SNAP_PAGE_VALID && pg.generation == 1u && page_is_ff(&t, 1),
         "page0 is valid and page1 stays erased");

  /* Save changed config to the erased other page: no erase needed. */
  p.service_mode = 0;
  flash_reset_journal(&t.flash);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_OK &&
         rep.target_page == 1u && rep.generation == 2u && rep.erase_count == 0u,
         "second save writes generation 2 to the erased page without erase");
  expect(t.flash.erase_count[0] == 0 && t.flash.erase_count[1] == 0,
         "erased target is not erased again");
  config_snapshot_page_t pages[2];
  config_snapshot_inspect_page(t.flash.pages[0], &r, &pages[0]);
  config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
  config_selection_t sel;
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_VALID &&
         sel.active_page == 1 && sel.active.generation == 2u,
         "selection chooses the newer generation 2");
  expect(t.flash.op_count[FLASH_OP_PROGRAM16] > 0, "sanity: program operations were counted");

  /* Third save erases exactly the older page0, never the active page1. */
  flash_reset_journal(&t.flash);
  t.unlock_count = t.lock_count = 0;
  uint8_t active_before[CONFIG_SNAPSHOT_PAGE_BYTES];
  memcpy(active_before, t.flash.pages[1], sizeof(active_before));
  expect(config_snapshot_save(&b, &r, &l3, &p, &rep) == CONFIG_SAVE_OK &&
         rep.target_page == 0u && rep.generation == 3u && rep.erase_count == 1u,
         "third save erases the older page and writes generation 3");
  expect(t.flash.erase_count[0] == 1 && t.flash.erase_count[1] == 0,
         "exactly one erase is performed on the old target page");
  expect(memcmp(active_before, t.flash.pages[1], sizeof(active_before)) == 0,
         "the previously active page is left untouched");
  expect(neighbors_ok(&t), "neighboring pages stay untouched across saves");
  expect(t.unlock_count == 1 && t.lock_count == 1, "Flash is locked after the transaction");

  /* Commit is programmed once and is the last program operation. */
  flash_reset_journal(&t.flash);
  config_logical_t l4 = logical_default(4u);
  l4.i_max_left = l4.i_max_right = 9000;
  expect(config_snapshot_save(&b, &r, &l4, &p, &rep) == CONFIG_SAVE_OK,
         "fourth save succeeds");
  size_t commits = 0;
  for (size_t i = 0; i < t.flash.journal_len; i++) {
    flash_op_t op; int page, off; uint16_t val; flash_result_t res;
    flash_journal_op_at(&t.flash, i, &op, &page, &off, &val, &res);
    if (op == FLASH_OP_PROGRAM16 && val == CONFIG_SNAPSHOT_COMMIT) commits++;
  }
  expect(commits == 1, "commit16 is programmed exactly once");
}

static void test_generation_overflow_and_binding(void) {
  test_io_t t;
  io_init(&t);
  config_snapshot_rules_t r = rules_default();
  config_logical_t lmax = logical_default(0xFFFFFFFFu);
  config_logical_t lnext = logical_default(1u);
  lnext.i_max_left = lnext.i_max_right = 10000;
  uint8_t img[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&lmax, &binding, img, CONFIG_SNAPSHOT_COMMIT);
  install_page(&t, 0, img);
  config_save_permissions_t p = perms_ok();
  config_flash_backend_t b = io_backend(&t);
  config_save_report_t rep;
  expect(config_snapshot_save(&b, &r, &lnext, &p, &rep) == CONFIG_SAVE_REFUSED &&
         t.unlock_count == 0 && t.op_count == 0,
         "generation overflow refuses before unlock/erase/program");

  /* Foreign UID is rejected and never silently falls back to an old page. */
  config_binding_t foreign = binding;
  foreign.uid[0] ^= 0x01u;
  uint8_t foreign_img[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&lnext, &foreign, foreign_img, CONFIG_SNAPSHOT_COMMIT);
  io_init(&t);
  install_page(&t, 0, img);          /* valid page for our board */
  install_page(&t, 1, foreign_img);  /* completed snapshot for another board */
  config_snapshot_page_t pages[2];
  config_snapshot_inspect_page(t.flash.pages[0], &r, &pages[0]);
  config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
  config_selection_t sel;
  expect(pages[1].state == CONFIG_SNAP_PAGE_CORRUPT &&
         pages[1].error == CONFIG_SNAP_ERR_BINDING &&
         config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_INVALID,
         "foreign UID page invalidates selection instead of choosing the old page");
}

static void test_abort_each_program16(void) {
  config_snapshot_rules_t r = rules_default();
  config_logical_t l1 = logical_default(1u), l2 = logical_default(2u);
  l2.i_max_left = l2.i_max_right = 10000;
  config_save_permissions_t p = perms_ok();
  uint8_t img1[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&l1, &binding, img1, CONFIG_SNAPSHOT_COMMIT);

  test_io_t probe;
  io_init(&probe);
  install_page(&probe, 0, img1);
  config_flash_backend_t pb = io_backend(&probe);
  config_save_report_t prep;
  expect(config_snapshot_save(&pb, &r, &l2, &p, &prep) == CONFIG_SAVE_OK,
         "probe save succeeds before abort sweep");
  int total_programs = (int)prep.program_count;
  expect(total_programs > 2, "probe counted program16 operations");

  for (int k = 0; k < total_programs; k++) {
    test_io_t t;
    io_init(&t);
    install_page(&t, 0, img1);
    flash_inject_io_error_after(&t.flash, FLASH_OP_PROGRAM16, 1, -1, k, 1);
    config_flash_backend_t b = io_backend(&t);
    config_save_report_t rep;
    config_save_result_t res = config_snapshot_save(&b, &r, &l2, &p, &rep);
    int is_commit = (k == total_programs - 1);
    expect(res == (is_commit ? CONFIG_SAVE_UNCERTAIN : CONFIG_SAVE_IO_ERROR),
           is_commit ? "abort in commit returns UNCERTAIN" : "abort before commit returns IO_ERROR");
    expect(memcmp(t.flash.pages[0], img1, CONFIG_SNAPSHOT_PAGE_BYTES) == 0,
           "source page is unchanged after an interrupted program");
    expect(t.unlock_count == 1 && t.lock_count == 1, "Flash is locked after abort");
    expect(neighbors_ok(&t), "neighboring pages are unchanged after abort");
    config_snapshot_page_t pages[2];
    config_snapshot_inspect_page(t.flash.pages[0], &r, &pages[0]);
    config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
    config_selection_t sel;
    config_selection_status_t st = config_snapshot_select(pages, &r, &sel);
    expect(st == CONFIG_SELECT_VALID || st == CONFIG_SELECT_INTERRUPTED,
           "abort never yields a mixed/invalid active selection");
    if (st == CONFIG_SELECT_VALID || st == CONFIG_SELECT_INTERRUPTED) {
      expect(sel.active_page == 0 && sel.active.generation == 1u,
             "old generation 1 remains the active snapshot after abort");
    }
    if (is_commit) {
      /* The injected commit error happens before the bit change in the model. */
      expect(pages[1].state == CONFIG_SNAP_PAGE_INCOMPLETE,
             "failed commit leaves the new page incomplete");
    }
  }
}

static void test_commit_readback_and_program_faults(void) {
  config_snapshot_rules_t r = rules_default();
  config_logical_t l1 = logical_default(1u), l2 = logical_default(2u);
  l2.i_max_left = l2.i_max_right = 10000;
  config_save_permissions_t p = perms_ok();
  uint8_t img1[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&l1, &binding, img1, CONFIG_SNAPSHOT_COMMIT);

  /* Commit succeeds, readback fails: UNCERTAIN, but next startup selects new. */
  test_io_t t;
  io_init(&t);
  install_page(&t, 0, img1);
  t.fail_read_after_commit = 1;
  config_flash_backend_t b = io_backend(&t);
  config_save_report_t rep;
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_UNCERTAIN,
         "lost readback after commit reports UNCERTAIN");
  config_snapshot_page_t pages[2];
  config_snapshot_inspect_page(t.flash.pages[0], &r, &pages[0]);
  config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
  config_selection_t sel;
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_VALID &&
         sel.active_page == 1 && sel.active.generation == 2u,
         "committed new generation is selected on the next inspection");
  expect(t.unlock_count == 1 && t.lock_count == 1, "Flash is locked after UNCERTAIN");

  /* Corrupted readback after commit: UNCERTAIN, still valid on disk. */
  io_init(&t);
  install_page(&t, 0, img1);
  t.corrupt_read_after_commit = 1;
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_UNCERTAIN,
         "corrupt readback after commit reports UNCERTAIN");
  config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
  expect(pages[1].state == CONFIG_SNAP_PAGE_VALID, "committed page is valid despite readback corruption");

  /* Program lie before commit: body verification fails, no commit. */
  io_init(&t);
  install_page(&t, 0, img1);
  flash_inject_program_lie(&t.flash, 1, 0, 0x4647u);
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         t.saw_commit == 0, "lying program before commit fails body verification without commit");
  expect(memcmp(t.flash.pages[0], img1, CONFIG_SNAPSHOT_PAGE_BYTES) == 0,
         "source page survives a lying program");

  /* Program partial error before commit. */
  io_init(&t);
  install_page(&t, 0, img1);
  flash_inject_program_result(&t.flash, 1, 0, 0x4647u);
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         t.saw_commit == 0, "partial program error stops before commit");
  expect(memcmp(t.flash.pages[0], img1, CONFIG_SNAPSHOT_PAGE_BYTES) == 0,
         "source page survives a partial program error");

  /* Power failure mid-sequence and deadline timeout. */
  io_init(&t);
  install_page(&t, 0, img1);
  t.power_fail_after_ops = 3;
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         t.saw_commit == 0, "power loss stops the sequence before commit");
  expect(memcmp(t.flash.pages[0], img1, CONFIG_SNAPSHOT_PAGE_BYTES) == 0,
         "source page survives power loss");

  io_init(&t);
  install_page(&t, 0, img1);
  t.op_cost_ms = 10;
  p.deadline_ms = 25;
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         t.saw_commit == 0, "deadline stops the sequence before commit");
  p.deadline_ms = 0;

  /* Unlock failure and read error before any write. */
  io_init(&t);
  install_page(&t, 0, img1);
  t.unlock_fail = 1;
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         t.op_count == 0, "unlock failure performs no erase/program");

  io_init(&t);
  install_page(&t, 0, img1);
  flash_inject_io_error(&t.flash, FLASH_OP_READ, 0, 0, 1);
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         t.unlock_count == 0 && t.op_count == 0, "read error before save performs no write/unlock");
}

static void test_erase_failures(void) {
  config_snapshot_rules_t r = rules_default();
  config_logical_t l1 = logical_default(1u), l2 = logical_default(2u), l3 = logical_default(3u);
  l2.i_max_left = l2.i_max_right = 11000;
  l3.n_max_left = l3.n_max_right = 15000;
  config_save_permissions_t p = perms_ok();
  uint8_t img1[CONFIG_SNAPSHOT_PAGE_BYTES], img2[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&l1, &binding, img1, CONFIG_SNAPSHOT_COMMIT);
  oracle_encode(&l2, &binding, img2, CONFIG_SNAPSHOT_COMMIT);

  /* Erase error before changing bytes: active gen2 preserved, old gen1 intact. */
  test_io_t t;
  io_init(&t);
  install_page(&t, 0, img1);
  install_page(&t, 1, img2);
  flash_inject_io_error(&t.flash, FLASH_OP_ERASE, 0, 0, 1);
  config_flash_backend_t b = io_backend(&t);
  config_save_report_t rep;
  expect(config_snapshot_save(&b, &r, &l3, &p, &rep) == CONFIG_SAVE_IO_ERROR,
         "erase failure aborts the save");
  expect(memcmp(t.flash.pages[0], img1, sizeof(img1)) == 0 &&
         memcmp(t.flash.pages[1], img2, sizeof(img2)) == 0,
         "failed erase leaves both pages byte-for-byte unchanged");
  expect(t.flash.op_count[FLASH_OP_PROGRAM16] == 0 && t.unlock_count == 1 && t.lock_count == 1,
         "no program follows a failed erase; Flash is locked");

  /* Repeated erase failure during retry. */
  flash_reset_journal(&t.flash);
  flash_inject_io_error(&t.flash, FLASH_OP_ERASE, 0, 0, 1);
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l3, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         memcmp(t.flash.pages[0], img1, sizeof(img1)) == 0 &&
         memcmp(t.flash.pages[1], img2, sizeof(img2)) == 0,
         "repeated erase failure still preserves both proven-good pages");

  /* Partial erase mask leaves a damaged old page; source/newer untouched. */
  io_init(&t);
  install_page(&t, 0, img1);
  install_page(&t, 1, img2);
  uint8_t mask[FLASH_PAGE_SIZE];
  memset(mask, 0x00, sizeof(mask));
  for (int i = 0; i < FLASH_PAGE_SIZE; i += 7) mask[i] = 0x80u;
  flash_inject_erase_mask(&t.flash, 0, mask);
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l3, &p, &rep) == CONFIG_SAVE_IO_ERROR &&
         memcmp(t.flash.pages[1], img2, sizeof(img2)) == 0,
         "partial erase preserves the active newer page");
  expect(neighbors_ok(&t) && t.lock_count == 1, "partial erase preserves neighbors and locks Flash");
  config_snapshot_page_t pages[2];
  config_snapshot_inspect_page(t.flash.pages[0], &r, &pages[0]);
  config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
  config_selection_t sel;
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_INVALID,
         "partially erased old page is not selected as valid");
}

static void build_legacy_page(uint8_t page[CONFIG_SNAPSHOT_PAGE_BYTES]) {
  memset(page, 0xFF, CONFIG_SNAPSHOT_PAGE_BYTES);
  page[0] = 0x00; page[1] = 0x00;       /* legacy VALID */
  page[4] = 0x23; page[5] = 0x00;       /* data 0x0023 */
  page[6] = 0xE8; page[7] = 0x03;       /* virt 1000 */
}

static void test_migration(void) {
  config_snapshot_rules_t r = rules_default();
  config_logical_t l = logical_default(1u);
  config_save_permissions_t p = perms_ok();
  p.service_mode = 1;
  test_io_t t;
  io_init(&t);
  uint8_t legacy[CONFIG_SNAPSHOT_PAGE_BYTES];
  build_legacy_page(legacy);
  install_page(&t, 0, legacy);
  memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  uint32_t legacy_hash = oracle_crc32(legacy, CONFIG_SNAPSHOT_PAGE_BYTES);

  config_flash_backend_t b = io_backend(&t);
  config_migration_report_t mrep;
  expect(config_snapshot_migrate_legacy(&b, &r, &l, &p, 0u, 1u, &mrep) == CONFIG_SAVE_OK &&
         mrep.target_valid == 1u && mrep.source_preserved == 1u &&
         mrep.source_hash == legacy_hash,
         "migration writes a new snapshot to the free page and preserves the legacy source");
  expect(memcmp(t.flash.pages[0], legacy, sizeof(legacy)) == 0 && neighbors_ok(&t),
         "migration leaves the legacy source and neighbors untouched");
  config_snapshot_page_t tp;
  config_snapshot_inspect_page(t.flash.pages[1], &r, &tp);
  expect(tp.state == CONFIG_SNAP_PAGE_VALID && tp.generation == 1u,
         "migration target is a valid generation 1 snapshot");

  /* Repeating migration must not write over the existing target. */
  flash_reset_journal(&t.flash);
  uint32_t u0 = (uint32_t)t.unlock_count;
  int ops0 = t.op_count;
  expect(config_snapshot_migrate_legacy(&b, &r, &l, &p, 0u, 1u, &mrep) == CONFIG_SAVE_REFUSED &&
         (uint32_t)t.unlock_count == u0 && t.op_count == ops0,
         "repeated migration refuses without writing an identical target");

  /* Service completion erases only the verified legacy source. */
  uint8_t target_before[CONFIG_SNAPSHOT_PAGE_BYTES];
  memcpy(target_before, t.flash.pages[1], sizeof(target_before));
  expect(config_snapshot_migration_complete(&b, &r, &p, 0u, 1u, legacy_hash, &mrep) == CONFIG_SAVE_OK &&
         mrep.source_preserved == 0u && mrep.target_valid == 1u,
         "verified migration completion erases the legacy source");
  expect(page_is_ff(&t, 0) && memcmp(t.flash.pages[1], target_before, sizeof(target_before)) == 0,
         "completion leaves the new snapshot intact and the old page erased");

  /* Rollback after a new migration restores the legacy-only layout. */
  io_init(&t);
  install_page(&t, 0, legacy);
  memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  b = io_backend(&t);
  expect(config_snapshot_migrate_legacy(&b, &r, &l, &p, 0u, 1u, &mrep) == CONFIG_SAVE_OK,
         "second migration for rollback succeeds");
  expect(config_snapshot_migration_rollback(&b, &r, &p, 0u, 1u, legacy_hash, &mrep) == CONFIG_SAVE_OK &&
         mrep.source_preserved == 1u && mrep.target_valid == 0u,
         "service rollback erases the new target and keeps the legacy source");
  expect(memcmp(t.flash.pages[0], legacy, sizeof(legacy)) == 0 && page_is_ff(&t, 1),
         "rollback leaves the legacy source byte-identical and target erased");

  /* Abort at each program16 during migration. */
  test_io_t probe;
  io_init(&probe);
  install_page(&probe, 0, legacy);
  memset(probe.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  b = io_backend(&probe);
  expect(config_snapshot_migrate_legacy(&b, &r, &l, &p, 0u, 1u, &mrep) == CONFIG_SAVE_OK,
         "probe migration succeeds");
  /* Program count is observed through the flash model journal. */
  int total_programs = (int)flash_journal_count(&probe.flash, FLASH_OP_PROGRAM16);
  expect(total_programs > 2, "migration probe counted program16 operations");
  for (int k = 0; k < total_programs; k++) {
    io_init(&t);
    install_page(&t, 0, legacy);
    memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
    flash_inject_io_error_after(&t.flash, FLASH_OP_PROGRAM16, 1, -1, k, 1);
    b = io_backend(&t);
    config_save_result_t res = config_snapshot_migrate_legacy(&b, &r, &l, &p, 0u, 1u, &mrep);
    int is_commit = (k == total_programs - 1);
    expect(res == (is_commit ? CONFIG_SAVE_UNCERTAIN : CONFIG_SAVE_IO_ERROR),
           "migration abort returns IO_ERROR before commit and UNCERTAIN in commit");
    expect(memcmp(t.flash.pages[0], legacy, sizeof(legacy)) == 0 && neighbors_ok(&t),
           "migration abort preserves the legacy source and neighbors");
    expect(t.unlock_count == 1 && t.lock_count == 1, "migration abort locks Flash");
  }

  /* Abort during migration completion (erase of legacy source). */
  io_init(&t);
  install_page(&t, 0, legacy);
  memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  b = io_backend(&t);
  expect(config_snapshot_migrate_legacy(&b, &r, &l, &p, 0u, 1u, &mrep) == CONFIG_SAVE_OK,
         "migration succeeds before completion abort");
  flash_reset_journal(&t.flash);
  flash_inject_io_error(&t.flash, FLASH_OP_ERASE, 0, 0, 1);
  expect(config_snapshot_migration_complete(&b, &r, &p, 0u, 1u, legacy_hash, &mrep) == CONFIG_SAVE_IO_ERROR &&
         memcmp(t.flash.pages[0], legacy, sizeof(legacy)) == 0,
         "failed completion erase preserves the legacy source");
  config_snapshot_page_t tp2;
  config_snapshot_inspect_page(t.flash.pages[1], &r, &tp2);
  expect(tp2.state == CONFIG_SNAP_PAGE_VALID, "target snapshot stays valid after failed completion");
}

static void test_recovery_and_reporting(void) {
  config_snapshot_rules_t r = rules_default();
  config_logical_t l1 = logical_default(1u), l2 = logical_default(2u), l3 = logical_default(3u);
  l2.i_max_left = l2.i_max_right = 11000;
  l3.n_max_left = l3.n_max_right = 15000;
  config_save_permissions_t p = perms_ok();
  config_save_permissions_t ps = perms_ok();
  ps.service_mode = 1;
  uint8_t img1[CONFIG_SNAPSHOT_PAGE_BYTES], img2[CONFIG_SNAPSHOT_PAGE_BYTES];
  oracle_encode(&l1, &binding, img1, CONFIG_SNAPSHOT_COMMIT);
  oracle_encode(&l2, &binding, img2, CONFIG_SNAPSHOT_COMMIT);

  /* Interrupted save: service discard clears the incomplete target. */
  test_io_t t;
  io_init(&t);
  install_page(&t, 0, img1);
  flash_inject_io_error_after(&t.flash, FLASH_OP_PROGRAM16, 1, -1, 3, 1);
  config_flash_backend_t b = io_backend(&t);
  config_save_report_t rep;
  expect(config_snapshot_save(&b, &r, &l2, &p, &rep) == CONFIG_SAVE_IO_ERROR,
         "interrupted save leaves an incomplete target");
  config_snapshot_page_t pages[2];
  config_snapshot_inspect_page(t.flash.pages[0], &r, &pages[0]);
  config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
  config_selection_t sel;
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_INTERRUPTED,
         "interrupted save blocks selection as INTERRUPTED");
  flash_clear_injections(&t.flash);
  config_discard_report_t drep;
  int ops_before = t.op_count;
  uint32_t unlock_before = (uint32_t)t.unlock_count;
  expect(config_snapshot_service_discard_inactive(&b, &r, &p, &drep) == CONFIG_SAVE_REFUSED &&
         t.op_count == ops_before && (uint32_t)t.unlock_count == unlock_before,
         "discard without service mode is refused");
  expect(config_snapshot_service_discard_inactive(&b, &r, &ps, &drep) == CONFIG_SAVE_OK &&
         drep.active_page == 0u && drep.discarded_page == 1u && drep.active_preserved == 1u,
         "service discard clears the incomplete inactive target");
  expect(page_is_ff(&t, 1) && memcmp(t.flash.pages[0], img1, sizeof(img1)) == 0,
         "discard preserves the active page and erases only the incomplete target");
  config_snapshot_inspect_page(t.flash.pages[0], &r, &pages[0]);
  config_snapshot_inspect_page(t.flash.pages[1], &r, &pages[1]);
  expect(config_snapshot_select(pages, &r, &sel) == CONFIG_SELECT_VALID && sel.active_page == 0,
         "after discard the active snapshot is selectable again");

  /* Partial erase of the old target: discard clears the corrupt inactive page. */
  io_init(&t);
  install_page(&t, 0, img1);
  install_page(&t, 1, img2);
  uint8_t mask[FLASH_PAGE_SIZE];
  memset(mask, 0, sizeof(mask));
  for (int i = 0; i < FLASH_PAGE_SIZE; i += 11) mask[i] = 0x80u;
  flash_inject_erase_mask(&t.flash, 0, mask);
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l3, &p, &rep) == CONFIG_SAVE_IO_ERROR,
         "partial erase fails the save");
  flash_clear_injections(&t.flash);
  expect(config_snapshot_service_discard_inactive(&b, &r, &ps, &drep) == CONFIG_SAVE_OK &&
         drep.active_page == 1u && drep.discarded_page == 0u,
         "service discard clears a partially erased inactive page");
  expect(page_is_ff(&t, 0) && memcmp(t.flash.pages[1], img2, sizeof(img2)) == 0,
         "discard preserves the newer active page after partial erase");

  /* Interrupted migration before commit: discard the incomplete target, retry. */
  uint8_t legacy[CONFIG_SNAPSHOT_PAGE_BYTES];
  build_legacy_page(legacy);
  uint32_t legacy_hash = oracle_crc32(legacy, CONFIG_SNAPSHOT_PAGE_BYTES);
  io_init(&t);
  install_page(&t, 0, legacy);
  memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  flash_inject_io_error_after(&t.flash, FLASH_OP_PROGRAM16, 1, -1, 2, 1);
  b = io_backend(&t);
  config_migration_report_t mrep;
  expect(config_snapshot_migrate_legacy(&b, &r, &l1, &ps, 0u, 1u, &mrep) == CONFIG_SAVE_IO_ERROR,
         "migration abort leaves an incomplete target");
  flash_clear_injections(&t.flash);
  expect(config_snapshot_service_discard_inactive(&b, &r, &ps, &drep) == CONFIG_SAVE_OK &&
         drep.active_page == 0u && drep.discarded_page == 1u,
         "service discard clears an interrupted migration target");
  expect(page_is_ff(&t, 1) && memcmp(t.flash.pages[0], legacy, sizeof(legacy)) == 0,
         "migration discard preserves the legacy source");
  expect(config_snapshot_migrate_legacy(&b, &r, &l1, &ps, 0u, 1u, &mrep) == CONFIG_SAVE_OK,
         "migration can be retried after discarding the incomplete target");

  /* Partial erase during migration completion: discard the damaged source. */
  io_init(&t);
  install_page(&t, 0, legacy);
  memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  b = io_backend(&t);
  expect(config_snapshot_migrate_legacy(&b, &r, &l1, &ps, 0u, 1u, &mrep) == CONFIG_SAVE_OK,
         "migration succeeds before partial completion erase");
  flash_inject_erase_mask(&t.flash, 0, mask);
  expect(config_snapshot_migration_complete(&b, &r, &ps, 0u, 1u, legacy_hash, &mrep) == CONFIG_SAVE_UNCERTAIN &&
         mrep.source_preserved == 0u && mrep.target_valid == 1u,
         "partial completion erase reports source lost and target valid");
  flash_clear_injections(&t.flash);
  expect(config_snapshot_service_discard_inactive(&b, &r, &ps, &drep) == CONFIG_SAVE_OK &&
         drep.active_page == 1u && drep.discarded_page == 0u,
         "service discard finishes recovery after partial source erase");
  expect(page_is_ff(&t, 0), "damaged legacy source is erased after verification of the new target");

  /* Report truthfulness when erase fails before changing bytes. */
  io_init(&t);
  install_page(&t, 0, legacy);
  memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  b = io_backend(&t);
  expect(config_snapshot_migrate_legacy(&b, &r, &l1, &ps, 0u, 1u, &mrep) == CONFIG_SAVE_OK,
         "migration fixture for failed completion");
  flash_inject_io_error(&t.flash, FLASH_OP_ERASE, 0, 0, 1);
  expect(config_snapshot_migration_complete(&b, &r, &ps, 0u, 1u, legacy_hash, &mrep) == CONFIG_SAVE_IO_ERROR &&
         mrep.source_preserved == 1u && mrep.target_valid == 1u,
         "failed erase before change reports source preserved and target valid");
  flash_clear_injections(&t.flash);
  flash_inject_io_error(&t.flash, FLASH_OP_ERASE, 1, 0, 1);
  expect(config_snapshot_migration_rollback(&b, &r, &ps, 0u, 1u, legacy_hash, &mrep) == CONFIG_SAVE_IO_ERROR &&
         mrep.source_preserved == 1u && mrep.target_valid == 1u,
         "failed rollback erase before change reports both pages intact");

  /* Migration refuses a source that already looks like new format. */
  io_init(&t);
  install_page(&t, 0, img1);
  memset(t.flash.pages[1], 0xFF, FLASH_PAGE_SIZE);
  b = io_backend(&t);
  expect(config_snapshot_migrate_legacy(&b, &r, &l1, &ps, 0u, 1u, &mrep) == CONFIG_SAVE_REFUSED &&
         t.op_count == 0, "migration refuses a new-format source page");

  /* First provisioning abort: one incomplete page and one erased page can be
   * discarded to EMPTY without a valid snapshot. */
  io_init(&t);
  p.service_mode = 1;
  l1.generation = 1u;
  flash_inject_io_error_after(&t.flash, FLASH_OP_PROGRAM16, 0, -1, 1, 1);
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l1, &p, &rep) == CONFIG_SAVE_IO_ERROR,
         "first provisioning abort leaves page0 incomplete and page1 erased");
  flash_clear_injections(&t.flash);
  config_flash_backend_t no_program = b;
  no_program.program16 = NULL;
  expect(config_snapshot_service_discard_inactive(&no_program, &r, &ps, &drep) == CONFIG_SAVE_OK &&
         drep.discarded_page == 0u && drep.active_preserved == 1u,
         "service discard clears a lone uncommitted page without program16");
  expect(page_is_ff(&t, 0) && page_is_ff(&t, 1),
         "discard of the lone incomplete page returns the pair to EMPTY");
  b = io_backend(&t);
  expect(config_snapshot_save(&b, &r, &l1, &p, &rep) == CONFIG_SAVE_OK,
         "provisioning succeeds after discarding the failed first write");

  /* A valid new snapshot plus a valid legacy source must use complete/rollback,
   * not the generic discard path. */
  io_init(&t);
  install_page(&t, 0, legacy);
  install_page(&t, 1, img1);
  b = io_backend(&t);
  int ops = t.op_count;
  expect(config_snapshot_service_discard_inactive(&b, &r, &ps, &drep) == CONFIG_SAVE_REFUSED &&
         t.op_count == ops && memcmp(t.flash.pages[0], legacy, sizeof(legacy)) == 0,
         "discard refuses to erase a valid legacy source beside a new snapshot");
}

int main(void) {
  test_codec_and_parser();
  test_selection();
  test_permissions_and_no_change();
  test_positive_transaction();
  test_generation_overflow_and_binding();
  test_abort_each_program16();
  test_commit_readback_and_program_faults();
  test_erase_failures();
  test_migration();
  test_recovery_and_reporting();
  printf(failures ? "config snapshot: %d failure(s)\n" : "config snapshot: all tests passed\n", failures);
  return failures ? 1 : 0;
}
