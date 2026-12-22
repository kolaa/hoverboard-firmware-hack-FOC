#include "transpotter_control.h"

void Transpotter_Evaluate(const TranspotterControlInput *in, TranspotterControlOutput *out) {
  out->enable = 0;
  out->applyMotion = 0;
  out->neutralEquivalent = in->timeoutGen ? 0 : 1;

  if (in->timeoutGen) return;                                  /* input loss */
  if (in->buttonInhibit || in->controlTimeoutLatched) return;  /* re-inhibit */

  if (in->distanceErr > 0) out->enable = 1;
  if (in->distanceErr > -300) {
    out->applyMotion = 1;
  } else {
    out->enable = 0;                                           /* too far: re-inhibit */
  }
}

uint8_t Transpotter_NextEnable(uint8_t prevEnable, const TranspotterControlOutput *out) {
  uint8_t next = prevEnable;
  if (out->enable) next = 1;
  if (!out->applyMotion) next = 0;
  return next;
}
