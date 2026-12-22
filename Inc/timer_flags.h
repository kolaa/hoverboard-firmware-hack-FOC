/*
 * Timer flag adapter.
 *
 * STM32 TIMx_SR flags are rc_w0: writing 0 clears, writing 1 leaves the flag
 * unchanged. The hardware-correct way to clear one flag is therefore the
 * inverse-mask write. A read-modify-write can lose a flag raised between the
 * read and the write (e.g. BIF), so firmware never uses one.
 *
 * The host register model is plain memory and cannot express rc_w0. There the
 * preserving clear is the observable equivalent (it keeps the other flags),
 * selected only for host builds.
 *
 * GD32 TIMERx_INTF semantics must be verified independently before the GD
 * port; do not assume the STM32 behaviour.
 */
#ifndef TIMER_FLAGS_H
#define TIMER_FLAGS_H

#include "stm32f1xx_hal.h"

static inline void TimerFlags_ClearUif(TIM_TypeDef *tim) {
#ifdef TIMER_FLAGS_HOST_MODEL
  tim->SR &= ~TIM_SR_UIF;              /* host: plain memory, keep other flags */
#else
  tim->SR = (uint16_t)~TIM_SR_UIF;     /* STM32 rc_w0 inverse-mask write */
#endif
}

#endif /* TIMER_FLAGS_H */
