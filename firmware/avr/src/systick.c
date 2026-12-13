/* 1 ms system tick on TCB2 (periodic interrupt mode, CLK_PER / 2 = 12 MHz). */
#include "systick.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>

static volatile uint32_t tick_ms;

ISR(TCB2_INT_vect)
{
    TCB2.INTFLAGS = TCB_CAPT_bm;
    tick_ms++;
}

void systick_init(void)
{
    TCB2.CCMP = (uint16_t)(F_CPU / 2u / 1000u - 1u);
    TCB2.CTRLB = TCB_CNTMODE_INT_gc;
    TCB2.INTCTRL = TCB_CAPT_bm;
    TCB2.CTRLA = TCB_CLKSEL_DIV2_gc | TCB_ENABLE_bm;
}

uint32_t millis(void)
{
    uint32_t v;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { v = tick_ms; }
    return v;
}
