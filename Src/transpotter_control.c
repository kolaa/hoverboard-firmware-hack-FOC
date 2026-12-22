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
