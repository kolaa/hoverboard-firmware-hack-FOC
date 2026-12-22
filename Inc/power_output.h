/*
 * Single owner of the bridge main-output-enable (MOE) decision.
 *
 * The state machine is portable and host-testable. It never touches a
 * register: power_output_runtime.c performs the two MOE writes under PRIMASK
 * and rechecks the predicate inside that section.
 *
 * Invariant: MOE may rise only for the current request generation, after the
 * ARM decision, a fresh neutral and a completed preparation. Any failed
 * condition revokes the generation; a stale requester can never re-enable.
 */
#ifndef POWER_OUTPUT_H
#define POWER_OUTPUT_H

#include <stdint.h>

typedef enum {
  POWER_OUTPUT_IDLE = 0,
  POWER_OUTPUT_PREPARING,
  POWER_OUTPUT_ARMED
} power_output_state_t;

typedef enum {
  POWER_OUTPUT_INHIBIT = 0,   /* keep or clear MOE */
  POWER_OUTPUT_PREPARE,       /* write safe CCRs, MOE stays 0 */
  POWER_OUTPUT_CONFIRM,      /* safe CCRs active, predicate rechecked: raise MOE */
  POWER_OUTPUT_HOLD          /* already armed and healthy: keep MOE */
} power_output_action_t;

/* Why MOE is currently off. Only CURRENT_LIMIT may be restored automatically. */
typedef enum {
  POWER_OFF_CAUSE_NONE = 0,
  POWER_OFF_CAUSE_CURRENT_LIMIT,
  POWER_OFF_CAUSE_REVOKED,
  POWER_OFF_CAUSE_HARDWARE_FAULT,
  POWER_OFF_CAUSE_UNEXPECTED
} power_off_cause_t;

typedef struct {
  uint8_t  armValid;         /* ControlSafety armed and ARM session valid */
  uint8_t  neutralFresh;     /* new neutral confirmed after ARM */
  uint8_t  inputsValid;      /* no input timeout / stale command */
  uint8_t  noFault;          /* both motors have no error code */
  uint8_t  powerOk;          /* PVD/LVD qualified */
  uint8_t  adcFresh;         /* ADC/DMA frame valid and recent */
  uint8_t  calibrationDone;  /* offset calibration finished */
  uint8_t  deadlineOk;       /* FOC deadline not exceeded */
  uint16_t leftCurrent;      /* DC-link current magnitudes */
  uint16_t rightCurrent;
  uint16_t currentLimit;
} power_output_inputs_t;

typedef struct {
  power_output_state_t state;
  uint32_t generation;           /* MOE-owner generation */
  uint32_t armedGeneration;
  uint32_t armGeneration;        /* logical ARM intent published by main */
  uint32_t requestArmGeneration; /* ARM intent the current request is bound to */
  uint32_t revokedThrough;       /* every ARM intent <= this is dead */
  uint8_t  armBound;
  uint8_t  exhausted;            /* 32-bit generation space exhausted */
  uint8_t  prepared;             /* safe CCRs written, update flags count from now */
  uint8_t  sawRightUpdate;
  uint8_t  sawLeftUpdate;
  uint8_t  chopping;
  uint8_t  offCause;             /* power_off_cause_t */
  uint8_t  goodFrames;
  uint32_t rejects;
  uint32_t enables;
  uint32_t revokes;
} power_output_t;

void power_output_init(power_output_t *p);

/* Main loop: publish the current logical ARM intent. A new intent supersedes
 * and fences an older pending/armed request. */
void power_output_set_arm_generation(power_output_t *p, uint32_t gen);

/* Publish a request for the current ARM intent. Idempotent for the same
 * intent; returns 0 if the intent was revoked or the generation space is
 * exhausted. */
uint32_t power_output_request(power_output_t *p);

/* Main loop / protective path: fence the current ARM intent and invalidate
 * the permission first. */
void power_output_revoke(power_output_t *p);

/* ROS ARM state: ARMED only after the owner confirmed the generation. */
uint8_t power_output_arm_status(uint8_t enable, uint8_t armRequested, int ownerArmed);

int power_output_generation_is_current(const power_output_t *p, uint32_t gen);
int power_output_is_armed(const power_output_t *p);
power_output_state_t power_output_state(const power_output_t *p);
power_off_cause_t power_output_off_cause(const power_output_t *p);

/* An MOE loss that was not caused by current chopping: latch the fault and
 * invalidate the permission. Never restores automatically. */
void power_output_note_unexpected(power_output_t *p, power_off_cause_t cause);
void power_output_note_restored(power_output_t *p);

/* The current-limit path cleared MOE: classify it before the owner runs, so a
 * real chop is restorable and not mistaken for an unexpected loss. */
void power_output_note_current_limit(power_output_t *p);

/* FOC interrupt: one step with fresh inputs and timer update flags.
 * rightUpdate/leftUpdate are the update-event flags observed this pass. */
power_output_action_t power_output_step(power_output_t *p, const power_output_inputs_t *in,
                                        uint32_t gen, uint8_t rightUpdate, uint8_t leftUpdate);

/* Readback decision after the two MOE writes. */
int power_output_moe_readback_ok(int wantOn, int rightMoe, int leftMoe);

/* Deadline with a reserve for the remaining path: enable is forbidden unless
 * the margin is strictly positive (budget > reserve). */
int power_output_deadline_ok(uint32_t elapsedCycles, uint32_t budgetCycles, uint32_t reserveCycles);

/* Called only after the two MOE writes were verified inside the critical
 * section. A stale generation is ignored. */
void power_output_mark_armed(power_output_t *p, uint32_t gen);

#endif /* POWER_OUTPUT_H */
