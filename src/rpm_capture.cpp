// The hardware half of rpm.h: TIM2 input capture on PIN_RPM_IN.
//
// The timer latches its own count at the edge, so a handler that runs late does not
// move the timestamp. TIM2 is 32-bit: at 1 us a tick it wraps every 71 minutes, and
// rpm_edge() only ever takes differences.

#include <Arduino.h>
#include <HardwareTimer.h>
#include "rpm.h"
#include "pins.h"

static HardwareTimer *_tim = nullptr;

static void _on_edge() { rpm_edge(TIM2->CCR1); }

void rpm_init() {
    if (_tim) return;
    _tim = new HardwareTimer(TIM2);

    // Eight samples in a row at 1/32 of the filter clock, which is a quarter of the
    // timer clock: a pulse shorter than about 3.8 us never reaches the counter.
    // That is the longest this timer can filter. U3 on the carrier has already
    // squared the signal up.
    _tim->setMode(1, TIMER_INPUT_CAPTURE_RISING, PIN_RPM_IN, FILTER_DTS32_N8);
    TIM2->CR1 = (TIM2->CR1 & ~TIM_CR1_CKD) | TIM_CR1_CKD_1;

    _tim->setPrescaleFactor(_tim->getTimerClkFreq() / 1000000UL);
    TIM2->ARR = 0xFFFFFFFFUL;       // the class only sets 16-bit periods
    _tim->attachInterrupt(1, _on_edge);
    _tim->refresh();
    _tim->resume();
}
