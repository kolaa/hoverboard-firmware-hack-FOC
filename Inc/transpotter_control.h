/*
 * Transpotter enable / re-inhibit decision, extracted from the VARIANT_TRANSPOTTER
 * block of main.c so it can be tested on the host.
 *
 * Conditions kept from the firmware:
 *  - a positive distance error requests motion;
 *  - motion is applied while the error is above -300;
 *  - a button sequence or a latched emergency re-inhibits;
 *  - loss of a fresh analog frame (timeoutGen) inhibits and is not neutral.
 */
#ifndef TRANSPOTTER_CONTROL_H
#define TRANSPOTTER_CONTROL_H

#include <stdint.h>

typedef struct {
  int32_t distanceErr;            /* distance - target, in ADC/position units */
  uint8_t timeoutGen;             /* analog input lost */
  uint8_t buttonInhibit;
  uint8_t controlTimeoutLatched;
} TranspotterControlInput;

typedef struct {
  uint8_t enable;                /* may request the MOE owner */
  uint8_t applyMotion;           /* write motor commands */
  uint8_t neutralEquivalent;     /* fresh analog frame (analog "neutral") */
} TranspotterControlOutput;

void Transpotter_Evaluate(const TranspotterControlInput *in, TranspotterControlOutput *out);

/* Next motor enable from the previous one and the evaluated output. The
 * intermediate range (-300, 0] keeps the previous value, as main.c did. */
uint8_t Transpotter_NextEnable(uint8_t prevEnable, const TranspotterControlOutput *out);

#endif /* TRANSPOTTER_CONTROL_H */
