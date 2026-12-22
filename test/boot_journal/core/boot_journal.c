#include "boot_journal.h"

#include <string.h>

#define BANK_A 0
#define BANK_B 1

static uint16_t get_u16(const uint8_t *p) { return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8)); }

static int page_of(int bank, int copy) { return bank * 2 + copy; }

static bool read_slot(boot_journal_t *j, int page, int slot, uint8_t out[BOOT_SLOT_SIZE]) {
  return j->storage.read(j->storage.ctx, (uint32_t)page, (uint32_t)slot * BOOT_SLOT_SIZE, BOOT_SLOT_SIZE, out) ==
         BOOT_IO_OK;
}

bool boot_journal_counter_allowed(uint32_t previous_limit, uint32_t slot, uint32_t *counter) {
  if (slot < 1 || slot > BOOT_ENTRY_SLOTS) {
    return false;
  }
  uint64_t value = (uint64_t)previous_limit + (uint64_t)slot;
  if (value > 0xFFFFFFFEull) {
    return false;
  }
  *counter = (uint32_t)value;
  return true;
}

bool boot_journal_next_generation(uint32_t generation, uint32_t previous_limit, uint32_t *next_generation,
                                  uint32_t *next_limit) {
  if (generation == 0) {
    return false;
  }
  uint64_t gen = (uint64_t)generation + 1;
  uint64_t limit = (uint64_t)previous_limit + 63;
  if (gen > 0xFFFFFFFFull) {
    return false;
  }
  if (limit >= 0xFFFFFFFEull) {
    return false;
  }
  if (limit != 63ull * (uint64_t)generation) {
    return false;
  }
  *next_generation = (uint32_t)gen;
  *next_limit = (uint32_t)limit;
  return true;
}

typedef struct {
  bool present;
  bool empty;
  uint32_t generation;
  uint32_t previous_limit;
  boot_copy_state_t copy_state[2];
} bank_header_t;

static boot_reason_t read_header(boot_journal_t *j, int bank, bank_header_t *out) {
  memset(out, 0, sizeof(*out));
  uint8_t c0[BOOT_SLOT_SIZE];
  uint8_t c1[BOOT_SLOT_SIZE];
  if (!read_slot(j, page_of(bank, 0), 0, c0) || !read_slot(j, page_of(bank, 1), 0, c1)) {
    return BOOT_REASON_IO_ERROR;
  }
  boot_record_decoded_t d0;
  boot_record_decoded_t d1;
  boot_record_error_t e0 = BOOT_RECORD_OK;
  boot_record_error_t e1 = BOOT_RECORD_OK;
  boot_copy_state_t s0 = boot_record_header_state(c0, &j->binding, &d0, &e0);
  boot_copy_state_t s1 = boot_record_header_state(c1, &j->binding, &d1, &e1);
  out->copy_state[0] = s0;
  out->copy_state[1] = s1;

  if (s0 == BOOT_COPY_E && s1 == BOOT_COPY_E) {
    out->empty = true;
    return BOOT_REASON_NONE;
  }
  if (s0 == BOOT_COPY_V && s1 == BOOT_COPY_V) {
    if (d0.generation != d1.generation || d0.counter != d1.counter ||
        d0.installation_id != d1.installation_id) {
      return BOOT_REASON_BAD_HEADER; /* contradicting mirrors: no silent pick */
    }
    out->present = true;
    out->generation = d0.generation;
    out->previous_limit = d0.counter;
    return BOOT_REASON_NONE;
  }
  if (e0 == BOOT_RECORD_ERR_INSTALLATION || e0 == BOOT_RECORD_ERR_UID || e1 == BOOT_RECORD_ERR_INSTALLATION ||
      e1 == BOOT_RECORD_ERR_UID) {
    return BOOT_REASON_WRONG_BINDING;
  }
  if ((s0 == BOOT_COPY_V && s1 == BOOT_COPY_E) || (s0 == BOOT_COPY_E && s1 == BOOT_COPY_V)) {
    return BOOT_REASON_AMBIGUOUS_TRANSFER;
  }
  return BOOT_REASON_BAD_HEADER;
}

/* An E/V header pair means an erase was interrupted: page 0 already erased,
 * page 1 still holds the old image. Only page 1 may be erased next, and only
 * once the five preconditions of ARM-12.1 section 4 are satisfied. */
static int ambiguous_erase_target(const bank_header_t *h, int bank) {
  if (h->copy_state[0] == BOOT_COPY_E && h->copy_state[1] == BOOT_COPY_V) {
    return page_of(bank, 1);
  }
  return -1;
}

/* Bank A must hold odd generations, bank B even ones. previous_limit is the
 * service boundary 63*(generation-1), computed in uint64. */
static bool header_consistent(const bank_header_t *h, int bank) {
  uint64_t expected = 63ull * ((uint64_t)h->generation - 1);
  if (expected > 0xFFFFFFFFull) {
    return false;
  }
  if ((uint32_t)expected != h->previous_limit) {
    return false;
  }
  bool odd = (h->generation & 1u) != 0;
  return (bank == BANK_A) ? odd : !odd;
}

typedef struct {
  int last_used;
  int pair_count;
  int consumed_count;
  int first_free;
  bool hole;
  bool counter_exhausted;
  int exhausted_slot;
  bool beyond_range_data;
  boot_reason_t invalid_reason;
} entry_scan_t;

static bool body_full(const uint8_t slot[BOOT_SLOT_SIZE], const uint8_t expected[BOOT_SLOT_SIZE]) {
  for (int h = 0; h < 15; h++) {
    if (get_u16(slot + 2 * h) != get_u16(expected + 2 * h)) {
      return false;
    }
  }
  return true;
}

/* Consumed pairs from the table in ARM-12.1 section 2.3, including the P
 * subcase footnotes. Everything else that is not E/E or V/V is X. */
static bool pair_consumed(const uint8_t a[BOOT_SLOT_SIZE], const uint8_t b[BOOT_SLOT_SIZE],
                          const uint8_t expected[BOOT_SLOT_SIZE], boot_copy_state_t ca, boot_copy_state_t cb) {
  if (ca == BOOT_COPY_P && cb == BOOT_COPY_E) {
    /* commit 0 cannot start while copy 1 is still erased: body1 comes first */
    return get_u16(a + 30) == 0xFFFF;
  }
  if (ca == BOOT_COPY_P && cb == BOOT_COPY_P) {
    if (!body_full(a, expected)) {
      return false; /* the first copy must carry the full body */
    }
    uint16_t commit_a = get_u16(a + 30);
    uint16_t commit_b = get_u16(b + 30);
    if (commit_a == 0xFFFF) {
      /* commit 1 cannot start before commit 0: the fixed order is
       * body0, body1, verify, commit0, commit1. */
      return commit_b == 0xFFFF;
    }
    /* commit 0 started: both bodies complete and equal, commit 1 untouched */
    return body_full(b, expected) && memcmp(a, b, 30) == 0 && commit_b == 0xFFFF;
  }
  if (ca == BOOT_COPY_V && cb == BOOT_COPY_P) {
    /* both bodies complete and equal; only commit 1 is unfinished */
    return memcmp(a, b, 30) == 0;
  }
  return false;
}

static boot_reason_t scan_entries(boot_journal_t *j, int bank, uint32_t generation, uint32_t previous_limit,
                                 entry_scan_t *out) {
  memset(out, 0, sizeof(*out));
  out->last_used = -1;
  out->first_free = -1;
  bool free_seen = false;

  for (int slot = 1; slot <= BOOT_ENTRY_SLOTS; slot++) {
    uint8_t a[BOOT_SLOT_SIZE];
    uint8_t b[BOOT_SLOT_SIZE];
    if (!read_slot(j, page_of(bank, 0), slot, a) || !read_slot(j, page_of(bank, 1), slot, b)) {
      return BOOT_REASON_IO_ERROR;
    }
    uint64_t counter64 = (uint64_t)previous_limit + (uint64_t)slot;
    if (counter64 > 0xFFFFFFFEull) {
      out->counter_exhausted = true; /* no number left from this slot on */
      out->exhausted_slot = slot;
      /* Nothing may be written beyond the representable range: any data
       * there is impossible geometry, not a usable journal. */
      if (!boot_slot_is_erased(a) || !boot_slot_is_erased(b)) {
        out->beyond_range_data = true;
      }
      for (int rest = slot + 1; rest <= BOOT_ENTRY_SLOTS; rest++) {
        uint8_t r0[BOOT_SLOT_SIZE];
        uint8_t r1[BOOT_SLOT_SIZE];
        if (!read_slot(j, page_of(bank, 0), rest, r0) || !read_slot(j, page_of(bank, 1), rest, r1)) {
          return BOOT_REASON_IO_ERROR;
        }
        if (!boot_slot_is_erased(r0) || !boot_slot_is_erased(r1)) {
          out->beyond_range_data = true;
        }
      }
      return BOOT_REASON_NONE;
    }
    boot_record_fields_t expected_fields = {
        .magic = BOOT_MAGIC_ENTRY, .generation = generation, .counter = (uint32_t)counter64, .slot = (uint16_t)slot};
    uint8_t expected[BOOT_SLOT_SIZE];
    boot_record_encode(expected, &expected_fields, &j->binding);
    boot_record_decoded_t decoded;
    boot_record_error_t detail;
    boot_copy_state_t ca = boot_record_copy_state(a, &j->binding, &expected_fields, &decoded, &detail);
    boot_copy_state_t cb = boot_record_copy_state(b, &j->binding, &expected_fields, &decoded, &detail);

    if (ca == BOOT_COPY_E && cb == BOOT_COPY_E) {
      if (!free_seen) {
        free_seen = true;
        out->first_free = slot;
      }
      continue;
    }
    if (free_seen) {
      out->hole = true; /* something is written after the first free slot */
      return BOOT_REASON_NONE;
    }
    if (ca == BOOT_COPY_V && cb == BOOT_COPY_V) {
      out->pair_count++;
      out->last_used = slot;
      continue;
    }
    if (pair_consumed(a, b, expected, ca, cb)) {
      out->consumed_count++;
      out->last_used = slot;
      continue;
    }
    out->invalid_reason = BOOT_REASON_INVALID_PAIR;
    return BOOT_REASON_NONE;
  }
  return BOOT_REASON_NONE;
}

/* A predecessor is proven when its header is the exact immediate predecessor,
 * every slot is used and at least one committed pair exists. Returns an I/O
 * error unchanged so the caller can give it priority over ambiguity. */
static boot_reason_t check_predecessor(boot_journal_t *j, int other, const bank_header_t *h_active,
                                       const bank_header_t *h_other, bool *proven) {
  *proven = false;
  if (!h_other->present) {
    return BOOT_REASON_NONE;
  }
  if ((uint64_t)h_other->generation + 1 != (uint64_t)h_active->generation) {
    return BOOT_REASON_NONE;
  }
  if ((uint64_t)h_other->previous_limit + 63 != (uint64_t)h_active->previous_limit) {
    return BOOT_REASON_NONE;
  }
  entry_scan_t es;
  boot_reason_t reason = scan_entries(j, other, h_other->generation, h_other->previous_limit, &es);
  if (reason != BOOT_REASON_NONE) {
    return reason;
  }
  if (es.invalid_reason != BOOT_REASON_NONE || es.hole || es.counter_exhausted) {
    return BOOT_REASON_NONE;
  }
  *proven = es.last_used == BOOT_ENTRY_SLOTS && es.pair_count >= 1;
  return BOOT_REASON_NONE;
}

static boot_reason_t bank_erased_state(boot_journal_t *j, int bank, bool *erased) {  *erased = true;
  for (int copy = 0; copy < 2; copy++) {
    for (int slot = 0; slot < BOOT_SLOTS_PER_PAGE; slot++) {
      uint8_t bytes[BOOT_SLOT_SIZE];
      if (!read_slot(j, page_of(bank, copy), slot, bytes)) {
        return BOOT_REASON_IO_ERROR;
      }
      if (!boot_slot_is_erased(bytes)) {
        *erased = false;
        return BOOT_REASON_NONE;
      }
    }
  }
  return BOOT_REASON_NONE;
}

static bool page_is_erased(boot_journal_t *j, int page, bool *erased) {
  *erased = true;
  for (int slot = 0; slot < BOOT_SLOTS_PER_PAGE; slot++) {
    uint8_t bytes[BOOT_SLOT_SIZE];
    if (!read_slot(j, page, slot, bytes)) {
      return false;
    }
    if (!boot_slot_is_erased(bytes)) {
      *erased = false;
      return true;
    }
  }
  return true;
}

/* ARM-12.1 section 4 and ARM-12.2 section 4, "check before resuming the
 * second erase". The target page 0 is already erased and page 1 still holds
 * the immediate predecessor. Erasing page 1 is allowed only when every
 * precondition holds. Returns false for a non-admissible snapshot;
 * *io_error distinguishes a read failure. */
static bool resume_erase_check(boot_journal_t *j, int source, const bank_header_t *hs, int target,
                               const bank_header_t *ht, boot_inspect_t *out, bool *io_error) {
  *io_error = false;
  if (!hs->present || hs->generation < 2 || !header_consistent(hs, source)) {
    return false;
  }

  /* 1. The source bank is complete and consistent. */
  entry_scan_t es;
  if (scan_entries(j, source, hs->generation, hs->previous_limit, &es) != BOOT_REASON_NONE) {
    *io_error = true;
    return false;
  }
  if (es.invalid_reason != BOOT_REASON_NONE || es.hole || es.counter_exhausted) {
    return false;
  }
  if (es.last_used != BOOT_ENTRY_SLOTS || es.pair_count < 1) {
    return false;
  }

  uint32_t next_generation;
  uint32_t next_limit;
  if (!boot_journal_next_generation(hs->generation, hs->previous_limit, &next_generation, &next_limit)) {
    return false;
  }
  (void)next_generation;

  /* 2. Target page 0 is fully erased (erase order is 0 then 1 only). */
  bool erased = false;
  if (!page_is_erased(j, page_of(target, 0), &erased)) {
    *io_error = true;
    return false;
  }
  if (!erased) {
    return false;
  }

  /* 3. Target page 1 header is exactly the immediate predecessor. */
  uint64_t old_limit64 = 63ull * ((uint64_t)hs->generation - 2);
  if (old_limit64 > 0xFFFFFFFFull) {
    return false;
  }
  uint32_t old_limit = (uint32_t)old_limit64;
  if ((uint64_t)old_limit + 63 != (uint64_t)hs->previous_limit) {
    return false;
  }
  uint8_t header[BOOT_SLOT_SIZE];
  if (!read_slot(j, page_of(target, 1), 0, header)) {
    *io_error = true;
    return false;
  }
  boot_record_decoded_t decoded;
  boot_record_error_t detail;
  if (boot_record_header_state(header, &j->binding, &decoded, &detail) != BOOT_COPY_V) {
    return false;
  }
  if (decoded.generation != hs->generation - 1 || decoded.counter != old_limit || decoded.slot != 0) {
    return false;
  }

  /* 4. First version: the whole remaining mirror is V and byte-identical to
   * the expected old range. Any gap, P or E is ambiguous after a reset. */
  for (int slot = 1; slot <= BOOT_ENTRY_SLOTS; slot++) {
    uint8_t bytes[BOOT_SLOT_SIZE];
    uint8_t expected[BOOT_SLOT_SIZE];
    if (!read_slot(j, page_of(target, 1), slot, bytes)) {
      *io_error = true;
      return false;
    }
    boot_record_fields_t fields = {.magic = BOOT_MAGIC_ENTRY,
                                   .generation = hs->generation - 1,
                                   .counter = old_limit + (uint32_t)slot,
                                   .slot = (uint16_t)slot};
    boot_record_encode(expected, &fields, &j->binding);
    if (memcmp(bytes, expected, BOOT_SLOT_SIZE) != 0) {
      return false;
    }
  }

  /* 5. Only target page 1 may be erased next; page 0 stays untouched. */
  out->status = BOOT_STATUS_OK;
  out->reason = BOOT_REASON_NONE;
  out->bank = source;
  out->generation = hs->generation;
  out->previous_limit = hs->previous_limit;
  out->last_used_slot = BOOT_ENTRY_SLOTS;
  out->next_counter = next_limit + 1;
  out->erase_target_page = ambiguous_erase_target(ht, target);
  out->plan = BOOT_PLAN_ROTATE;
  out->valid = true;
  return true;
}

const char *boot_reason_name(boot_reason_t reason) {
  switch (reason) {
    case BOOT_REASON_NONE: return "NONE";
    case BOOT_REASON_EMPTY_UNPROVISIONED: return "EMPTY_UNPROVISIONED";
    case BOOT_REASON_WRONG_BINDING: return "WRONG_BINDING";
    case BOOT_REASON_BAD_HEADER: return "BAD_HEADER";
    case BOOT_REASON_INVALID_PAIR: return "INVALID_PAIR";
    case BOOT_REASON_HOLE: return "HOLE";
    case BOOT_REASON_AMBIGUOUS_TRANSFER: return "AMBIGUOUS_TRANSFER";
    case BOOT_REASON_COUNTER_EXHAUSTED: return "COUNTER_EXHAUSTED";
    case BOOT_REASON_IO_ERROR: return "IO_ERROR";
    case BOOT_REASON_VERIFY_FAILED: return "VERIFY_FAILED";
    case BOOT_REASON_ALREADY_ATTEMPTED: return "ALREADY_ATTEMPTED";
    default: return "UNKNOWN";
  }
}

const char *boot_plan_name(boot_plan_t plan) {
  switch (plan) {
    case BOOT_PLAN_NONE: return "NONE";
    case BOOT_PLAN_APPEND: return "APPEND";
    case BOOT_PLAN_ROTATE: return "ROTATE";
    case BOOT_PLAN_CONTINUE_TRANSFER: return "CONTINUE_TRANSFER";
    case BOOT_PLAN_LOCKOUT: return "LOCKOUT";
    default: return "UNKNOWN";
  }
}

void boot_journal_init(boot_journal_t *journal, const boot_storage_t *storage, const boot_binding_t *binding,
                       bool provisioned) {
  memset(journal, 0, sizeof(*journal));
  journal->storage = *storage;
  journal->binding = *binding;
  journal->provisioned = provisioned;
}

static void lockout(boot_inspect_t *out, boot_reason_t reason) {
  out->status = BOOT_STATUS_LOCKOUT;
  out->reason = reason;
  out->plan = BOOT_PLAN_LOCKOUT;
  out->valid = false;
  /* Invariant: a locked-out result never authorizes an erase. */
  out->erase_target_page = -1;
}

void boot_journal_inspect(boot_journal_t *j, boot_inspect_t *out) {
  memset(out, 0, sizeof(*out));
  out->bank = -1;
  out->last_used_slot = -1;
  out->erase_target_page = -1;
  out->plan = BOOT_PLAN_LOCKOUT;

  /* installation_id 0 and 0xFFFFFFFF are reserved: never even scan with them. */
  if (j->binding.installation_id == 0 || j->binding.installation_id == 0xFFFFFFFFu) {
    lockout(out, BOOT_REASON_WRONG_BINDING);
    return;
  }

  /* The external provisioning witness gates every permissive transition,
   * including the resume-erase path. */
  if (!j->provisioned) {
    lockout(out, BOOT_REASON_EMPTY_UNPROVISIONED);
    return;
  }

  bank_header_t h[2];
  boot_reason_t hr[2];
  for (int bank = 0; bank < 2; bank++) {
    hr[bank] = read_header(j, bank, &h[bank]);
  }
  if (hr[0] == BOOT_REASON_IO_ERROR || hr[1] == BOOT_REASON_IO_ERROR) {
    lockout(out, BOOT_REASON_IO_ERROR);
    return;
  }
  if (hr[0] == BOOT_REASON_WRONG_BINDING || hr[1] == BOOT_REASON_WRONG_BINDING) {
    lockout(out, BOOT_REASON_WRONG_BINDING);
    return;
  }

  int present = (h[0].present ? 1 : 0) + (h[1].present ? 1 : 0);
  if (present == 0) {
    if (hr[0] == BOOT_REASON_AMBIGUOUS_TRANSFER || hr[1] == BOOT_REASON_AMBIGUOUS_TRANSFER) {
      lockout(out, BOOT_REASON_AMBIGUOUS_TRANSFER);
      return;
    }
    if (hr[0] == BOOT_REASON_BAD_HEADER || hr[1] == BOOT_REASON_BAD_HEADER) {
      lockout(out, BOOT_REASON_BAD_HEADER);
      return;
    }
    bool erased = true;
    for (int bank = 0; bank < 2 && erased; bank++) {
      boot_reason_t r = bank_erased_state(j, bank, &erased);
      if (r != BOOT_REASON_NONE) {
        lockout(out, r);
        return;
      }
    }
    lockout(out, erased ? BOOT_REASON_EMPTY_UNPROVISIONED : BOOT_REASON_BAD_HEADER);
    return;
  }

  int active;
  int other;
  if (present == 2) {
    if (h[0].generation == h[1].generation || !header_consistent(&h[0], BANK_A) ||
        !header_consistent(&h[1], BANK_B)) {
      lockout(out, BOOT_REASON_BAD_HEADER);
      return;
    }
    active = (h[0].generation > h[1].generation) ? 0 : 1;
    other = 1 - active;
    if ((uint64_t)h[active].generation != (uint64_t)h[other].generation + 1 ||
        (uint64_t)h[other].previous_limit + 63 != (uint64_t)h[active].previous_limit) {
      lockout(out, BOOT_REASON_BAD_HEADER);
      return;
    }
  } else {
    active = h[0].present ? 0 : 1;
    other = 1 - active;
    if (!header_consistent(&h[active], active)) {
      lockout(out, BOOT_REASON_BAD_HEADER);
      return;
    }
    if (hr[other] == BOOT_REASON_AMBIGUOUS_TRANSFER) {
      bool io_error = false;
      if (resume_erase_check(j, active, &h[active], other, &h[other], out, &io_error)) {
        return;
      }
      if (io_error) {
        lockout(out, BOOT_REASON_IO_ERROR);
        return;
      }
      lockout(out, BOOT_REASON_AMBIGUOUS_TRANSFER);
      return;
    }
    if (hr[other] == BOOT_REASON_BAD_HEADER) {
      lockout(out, BOOT_REASON_BAD_HEADER);
      return;
    }
    bool erased = false;
    boot_reason_t r = bank_erased_state(j, other, &erased);
    if (r != BOOT_REASON_NONE) {
      lockout(out, r);
      return;
    }
    if (!erased) {
      /* An empty header with data behind it is not a clean target. */
      lockout(out, BOOT_REASON_BAD_HEADER);
      return;
    }
  }

  entry_scan_t es;
  boot_reason_t sr = scan_entries(j, active, h[active].generation, h[active].previous_limit, &es);
  if (sr != BOOT_REASON_NONE) {
    lockout(out, sr);
    return;
  }
  if (es.invalid_reason != BOOT_REASON_NONE) {
    lockout(out, es.invalid_reason);
    return;
  }
  if (es.hole) {
    lockout(out, BOOT_REASON_HOLE);
    return;
  }
  if (es.beyond_range_data) {
    lockout(out, BOOT_REASON_BAD_HEADER);
    return;
  }
  if (es.counter_exhausted && es.last_used + 1 >= es.exhausted_slot) {
    lockout(out, BOOT_REASON_COUNTER_EXHAUSTED);
    return;
  }

  /* The external provisioning witness is required before any permissive
   * plan, whatever the bank already contains. (Checked at the entry now.) */

  out->bank = active;
  out->generation = h[active].generation;
  out->previous_limit = h[active].previous_limit;
  out->last_used_slot = es.last_used;

  bool has_pair = es.pair_count > 0;
  int next_slot = (es.last_used < 0) ? 1 : es.last_used + 1;

  if (!has_pair) {
    if (es.last_used == BOOT_ENTRY_SLOTS) {
      lockout(out, BOOT_REASON_INVALID_PAIR); /* all slots consumed, no pair */
      return;
    }
    if (!(h[active].generation == 1 && h[active].previous_limit == 0)) {
      bool proven = false;
      boot_reason_t pr = check_predecessor(j, other, &h[active], &h[other], &proven);
      if (pr != BOOT_REASON_NONE) {
        lockout(out, pr);
        return;
      }
      if (!proven) {
        lockout(out, BOOT_REASON_AMBIGUOUS_TRANSFER);
        return;
      }
    }
    uint32_t counter;
    if (!boot_journal_counter_allowed(h[active].previous_limit, (uint32_t)next_slot, &counter)) {
      lockout(out, BOOT_REASON_COUNTER_EXHAUSTED);
      return;
    }
    out->status = BOOT_STATUS_OK;
    out->valid = true;
    out->plan = (h[active].generation == 1 && h[active].previous_limit == 0) ? BOOT_PLAN_APPEND
                                                                            : BOOT_PLAN_CONTINUE_TRANSFER;
    out->next_counter = counter;
    return;
  }

  if (es.last_used == BOOT_ENTRY_SLOTS) {
    uint32_t next_generation;
    uint32_t next_limit;
    if (!boot_journal_next_generation(h[active].generation, h[active].previous_limit, &next_generation,
                                      &next_limit)) {
      if ((uint64_t)h[active].previous_limit + 63 >= 0xFFFFFFFEull) {
        lockout(out, BOOT_REASON_COUNTER_EXHAUSTED);
      } else {
        lockout(out, BOOT_REASON_BAD_HEADER);
      }
      return;
    }
    (void)next_generation;
    bool proven = false;
    boot_reason_t pr = check_predecessor(j, other, &h[active], &h[other], &proven);
    if (pr != BOOT_REASON_NONE) {
      lockout(out, pr);
      return;
    }
    if (!proven) {
      bool erased = false;
      boot_reason_t r = bank_erased_state(j, other, &erased);
      if (r != BOOT_REASON_NONE) {
        lockout(out, r);
        return;
      }
      if (!erased) {
        lockout(out, BOOT_REASON_AMBIGUOUS_TRANSFER);
        return;
      }
    } else {
      /* Old predecessor still in the target bank: page 0 must go first. */
      out->erase_target_page = page_of(other, 0);
    }
    out->status = BOOT_STATUS_OK;
    out->valid = true;
    out->plan = BOOT_PLAN_ROTATE;
    out->next_counter = next_limit + 1;
    return;
  }

  uint32_t counter;
  if (!boot_journal_counter_allowed(h[active].previous_limit, (uint32_t)next_slot, &counter)) {
    lockout(out, BOOT_REASON_COUNTER_EXHAUSTED);
    return;
  }
  /* A bank after the first generation only makes sense on top of a fully
   * proven predecessor, even for an ordinary append. */
  if (h[active].generation > 1) {
    bool proven = false;
    boot_reason_t pr = check_predecessor(j, other, &h[active], &h[other], &proven);
    if (pr != BOOT_REASON_NONE) {
      lockout(out, pr);
      return;
    }
    if (!proven) {
      lockout(out, BOOT_REASON_AMBIGUOUS_TRANSFER);
      return;
    }
  }
  out->status = BOOT_STATUS_OK;
  out->valid = true;
  out->plan = BOOT_PLAN_APPEND;
  out->next_counter = counter;
}

/* Write one halfword, skipping positions that are already erased. The write
 * order is fixed by the record format; a skipped FFFF is not an end marker. */
static boot_reason_t write_halfword(boot_journal_t *j, int page, int offset, uint16_t value) {
  if (value == 0xFFFF) {
    return BOOT_REASON_NONE;
  }
  if (j->storage.program16(j->storage.ctx, (uint32_t)page, (uint32_t)offset, value) != BOOT_IO_OK) {
    return BOOT_REASON_IO_ERROR;
  }
  return BOOT_REASON_NONE;
}

/* ARM-12.1 section 2.2 step 2: body 0, body 1, verify both, commit 0, commit 1,
 * verify both. Nothing is published before the last re-read.
 */
static boot_reason_t write_slot_pair(boot_journal_t *j, int bank, uint16_t slot, boot_magic_t magic,
                                     uint32_t generation, uint32_t counter) {
  uint8_t expected[BOOT_SLOT_SIZE];
  boot_record_fields_t fields = {
      .magic = magic, .generation = generation, .counter = counter, .slot = slot};
  boot_record_encode(expected, &fields, &j->binding);

  for (int copy = 0; copy < 2; copy++) {
    int page = page_of(bank, copy);
    int base = slot * BOOT_SLOT_SIZE;
    for (int h = 0; h < 15; h++) {
      boot_reason_t r = write_halfword(j, page, base + 2 * h, get_u16(expected + 2 * h));
      if (r != BOOT_REASON_NONE) {
        return r;
      }
    }
  }

  uint8_t a[BOOT_SLOT_SIZE];
  uint8_t b[BOOT_SLOT_SIZE];
  if (!read_slot(j, page_of(bank, 0), slot, a) || !read_slot(j, page_of(bank, 1), slot, b)) {
    return BOOT_REASON_IO_ERROR;
  }
  if (memcmp(a, expected, 30) != 0 || memcmp(b, expected, 30) != 0) {
    return BOOT_REASON_VERIFY_FAILED;
  }
  if (get_u16(a + 30) != 0xFFFF || get_u16(b + 30) != 0xFFFF) {
    return BOOT_REASON_VERIFY_FAILED;
  }

  if (write_halfword(j, page_of(bank, 0), slot * BOOT_SLOT_SIZE + 30, BOOT_COMMIT_VALUE) != BOOT_REASON_NONE) {
    return BOOT_REASON_IO_ERROR;
  }
  if (write_halfword(j, page_of(bank, 1), slot * BOOT_SLOT_SIZE + 30, BOOT_COMMIT_VALUE) != BOOT_REASON_NONE) {
    return BOOT_REASON_IO_ERROR;
  }

  if (!read_slot(j, page_of(bank, 0), slot, a) || !read_slot(j, page_of(bank, 1), slot, b)) {
    return BOOT_REASON_IO_ERROR;
  }
  if (memcmp(a, expected, BOOT_SLOT_SIZE) != 0 || memcmp(b, expected, BOOT_SLOT_SIZE) != 0) {
    return BOOT_REASON_VERIFY_FAILED;
  }
  return BOOT_REASON_NONE;
}

static boot_reason_t erase_and_verify(boot_journal_t *j, int page) {
  if (j->storage.erase_page(j->storage.ctx, (uint32_t)page) != BOOT_IO_OK) {
    return BOOT_REASON_IO_ERROR;
  }
  bool erased = false;
  if (!page_is_erased(j, page, &erased)) {
    return BOOT_REASON_IO_ERROR;
  }
  return erased ? BOOT_REASON_NONE : BOOT_REASON_VERIFY_FAILED;
}

/* Re-reads both source header mirrors and re-scans both source pages, requiring
 * the exact generation the scan selected, a complete bank and intact records. */
static boot_reason_t source_bank_intact(boot_journal_t *j, int bank, uint32_t generation,
                                        uint32_t previous_limit) {
  uint8_t c0[BOOT_SLOT_SIZE];
  uint8_t c1[BOOT_SLOT_SIZE];
  if (!read_slot(j, page_of(bank, 0), 0, c0) || !read_slot(j, page_of(bank, 1), 0, c1)) {
    return BOOT_REASON_IO_ERROR;
  }
  boot_record_decoded_t d0;
  boot_record_decoded_t d1;
  boot_record_error_t e0;
  boot_record_error_t e1;
  if (boot_record_header_state(c0, &j->binding, &d0, &e0) != BOOT_COPY_V ||
      boot_record_header_state(c1, &j->binding, &d1, &e1) != BOOT_COPY_V) {
    return BOOT_REASON_AMBIGUOUS_TRANSFER;
  }
  if (d0.generation != generation || d0.counter != previous_limit || d1.generation != generation ||
      d1.counter != previous_limit) {
    return BOOT_REASON_AMBIGUOUS_TRANSFER;
  }

  entry_scan_t es;
  boot_reason_t r = scan_entries(j, bank, generation, previous_limit, &es);
  if (r != BOOT_REASON_NONE) {
    return r;
  }
  if (es.invalid_reason != BOOT_REASON_NONE || es.hole) {
    return BOOT_REASON_AMBIGUOUS_TRANSFER;
  }
  if (es.counter_exhausted) {
    return BOOT_REASON_COUNTER_EXHAUSTED;
  }
  if (es.last_used != BOOT_ENTRY_SLOTS || es.pair_count < 1) {
    return BOOT_REASON_AMBIGUOUS_TRANSFER;
  }
  return BOOT_REASON_NONE;
}

void boot_journal_allocate_once(boot_journal_t *j, boot_alloc_t *out) {
  memset(out, 0, sizeof(*out));
  out->status = BOOT_STATUS_LOCKOUT;

  if (j->attempted) {
    out->reason = BOOT_REASON_ALREADY_ATTEMPTED;
    return;
  }
  j->attempted = true;

  boot_inspect_t scan;
  boot_journal_inspect(j, &scan);
  if (scan.status != BOOT_STATUS_OK) {
    out->reason = scan.reason;
    return;
  }

  uint32_t number = 0;
  uint32_t generation = scan.generation;
  boot_reason_t r = BOOT_REASON_NONE;

  if (scan.plan == BOOT_PLAN_APPEND || scan.plan == BOOT_PLAN_CONTINUE_TRANSFER) {
    uint64_t slot64 = (uint64_t)scan.next_counter - (uint64_t)scan.previous_limit;
    if (slot64 < 1 || slot64 > BOOT_ENTRY_SLOTS) {
      out->reason = BOOT_REASON_BAD_HEADER;
      return;
    }
    r = write_slot_pair(j, scan.bank, (uint16_t)slot64, BOOT_MAGIC_ENTRY, scan.generation, scan.next_counter);
    number = scan.next_counter;
  } else if (scan.plan == BOOT_PLAN_ROTATE) {
    int target = 1 - scan.bank;
    uint32_t next_generation = 0;
    uint32_t next_limit = 0;
    if (!boot_journal_next_generation(scan.generation, scan.previous_limit, &next_generation, &next_limit)) {
      out->reason = BOOT_REASON_COUNTER_EXHAUSTED;
      return;
    }

    /* ARM-12.2 section 4: erase target page 0, verify, then page 1, verify.
     * Only the target (the inactive bank) is ever erased; the source bank
     * stays byte-identical. The scanner must never name a source page. */
    if (scan.erase_target_page >= 0) {
      if (scan.erase_target_page / 2 != target) {
        out->reason = BOOT_REASON_AMBIGUOUS_TRANSFER;
        return;
      }
      if (scan.erase_target_page == target * 2 + 1) {
        /* Resuming the second erase: page 0 must already be fully erased. */
        bool erased0 = false;
        if (!page_is_erased(j, target * 2, &erased0)) {
          out->reason = BOOT_REASON_IO_ERROR;
          return;
        }
        if (!erased0) {
          out->reason = BOOT_REASON_AMBIGUOUS_TRANSFER;
          return;
        }
      }
      r = erase_and_verify(j, scan.erase_target_page);
      if (r != BOOT_REASON_NONE) {
        out->reason = r;
        return;
      }
      if (scan.erase_target_page == target * 2) {
        r = erase_and_verify(j, target * 2 + 1);
        if (r != BOOT_REASON_NONE) {
          out->reason = r;
          return;
        }
      }
    }

    bool erased0 = false;
    bool erased1 = false;
    if (!page_is_erased(j, target * 2, &erased0) || !page_is_erased(j, target * 2 + 1, &erased1)) {
      out->reason = BOOT_REASON_IO_ERROR;
      return;
    }
    if (!erased0 || !erased1) {
      out->reason = BOOT_REASON_VERIFY_FAILED;
      return;
    }

    /* Condition 5: the source bank must still be exactly what the scan saw
     * before the new header is created. */
    r = source_bank_intact(j, scan.bank, scan.generation, scan.previous_limit);
    if (r != BOOT_REASON_NONE) {
      out->reason = r;
      return;
    }

    r = write_slot_pair(j, target, 0, BOOT_MAGIC_HEADER, next_generation, next_limit);
    if (r == BOOT_REASON_NONE) {
      r = write_slot_pair(j, target, 1, BOOT_MAGIC_ENTRY, next_generation, next_limit + 1);
    }
    if (r != BOOT_REASON_NONE) {
      out->reason = r;
      return;
    }
    number = next_limit + 1;
    generation = next_generation;
  } else {
    out->reason = BOOT_REASON_AMBIGUOUS_TRANSFER;
    return;
  }

  if (r != BOOT_REASON_NONE) {
    out->reason = r;
    return;
  }

  out->status = BOOT_STATUS_OK;
  out->reason = BOOT_REASON_NONE;
  out->generation = generation;
  out->counter = number;
  out->boot_id = ((uint64_t)j->binding.installation_id << 32) | (uint64_t)number;
  out->valid = true;
}
