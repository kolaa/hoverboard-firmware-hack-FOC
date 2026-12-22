/*
 * Portable boot journal core: strict bank selection and read-only inspect.
 *
 * The core sees only four pages through a storage interface. It never gets a
 * pointer to the flash image. inspect is pure: it performs reads only.
 */
#ifndef BOOT_JOURNAL_BOOT_JOURNAL_H
#define BOOT_JOURNAL_BOOT_JOURNAL_H

#include <stdbool.h>
#include <stdint.h>

#include "boot_record.h"

#define BOOT_PAGE_COUNT 4
#define BOOT_BANK_COUNT 2

typedef enum { BOOT_IO_OK = 0, BOOT_IO_ERROR } boot_io_result_t;

typedef struct {
  void *ctx;
  boot_io_result_t (*read)(void *ctx, uint32_t page, uint32_t offset, uint32_t length, uint8_t *out);
  boot_io_result_t (*program16)(void *ctx, uint32_t page, uint32_t offset, uint16_t value);
  boot_io_result_t (*erase_page)(void *ctx, uint32_t page);
} boot_storage_t;

typedef enum { BOOT_STATUS_OK = 0, BOOT_STATUS_LOCKOUT } boot_status_t;

typedef enum {
  BOOT_REASON_NONE = 0,
  BOOT_REASON_EMPTY_UNPROVISIONED,
  BOOT_REASON_WRONG_BINDING,
  BOOT_REASON_BAD_HEADER,
  BOOT_REASON_INVALID_PAIR,
  BOOT_REASON_HOLE,
  BOOT_REASON_AMBIGUOUS_TRANSFER,
  BOOT_REASON_COUNTER_EXHAUSTED,
  BOOT_REASON_IO_ERROR,
  BOOT_REASON_VERIFY_FAILED,
  BOOT_REASON_ALREADY_ATTEMPTED
} boot_reason_t;

typedef enum {
  BOOT_PLAN_NONE = 0,
  BOOT_PLAN_APPEND,
  BOOT_PLAN_ROTATE,
  BOOT_PLAN_CONTINUE_TRANSFER,
  BOOT_PLAN_LOCKOUT
} boot_plan_t;

typedef struct {
  boot_status_t status;
  boot_reason_t reason;
  int bank;              /* 0 = A, 1 = B, -1 = unknown */
  uint32_t generation;
  uint32_t previous_limit;
  int last_used_slot;    /* -1 when nothing is used */
  uint32_t next_counter; /* meaningful for APPEND/ROTATE/CONTINUE_TRANSFER */
  int erase_target_page; /* -1 none, otherwise the physical page allowed to be erased next */
  boot_plan_t plan;
  bool valid;            /* true only together with BOOT_STATUS_OK */
} boot_inspect_t;

typedef struct {
  boot_storage_t storage;
  boot_binding_t binding;
  bool provisioned;
  bool attempted; /* allocate_once was already called in this run */
} boot_journal_t;

typedef struct {
  boot_status_t status;
  boot_reason_t reason;
  bool valid;
  uint32_t generation;
  uint32_t counter;
  uint64_t boot_id;
} boot_alloc_t;

void boot_journal_init(boot_journal_t *journal, const boot_storage_t *storage, const boot_binding_t *binding,
                       bool provisioned);

/* The only normal-boot operation. Clears the output on entry, scans once,
 * writes one mirrored pair and publishes valid=true only after both commits
 * and the final re-read of both slots. A second call in the same context is
 * ALREADY_ATTEMPTED with no I/O; a failed write is never retried. */
void boot_journal_allocate_once(boot_journal_t *journal, boot_alloc_t *out);

/* Pure read: never calls program16 or erase_page. */
void boot_journal_inspect(boot_journal_t *journal, boot_inspect_t *out);

/* Pure arithmetic helpers. All ranges are computed in uint64 before any
 * narrowing; a rejected value is never truncated into uint32. */
bool boot_journal_counter_allowed(uint32_t previous_limit, uint32_t slot, uint32_t *counter);
bool boot_journal_next_generation(uint32_t generation, uint32_t previous_limit, uint32_t *next_generation,
                                  uint32_t *next_limit);

const char *boot_reason_name(boot_reason_t reason);
const char *boot_plan_name(boot_plan_t plan);

#endif /* BOOT_JOURNAL_BOOT_JOURNAL_H */
