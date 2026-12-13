/*
 * Fan outputs and tacho inputs.
 *
 * Control input (hardware 15.11.2026): the PWM goes to the fan directly, as on the original mainboard. Per fan an
 * N-MOSFET AO3400A (Q11 exhaust, Q12 supply) with its drain on J4 pin 2 / 6 and 4.7 kOhm to +12 V; gate through
 * 100 Ohm on the AVR pin, 10 kOhm gate pull-up to 3.3 V. The stage inverts: AVR pin high = MOSFET on = 0 V at the fan,
 * low = 12 V. With the pin floating (reset, boot, crash) the pull-up switches the MOSFET on: the fan stands.
 * The pins are inverted in the port (INVEN), so the timer and everything above it work with the duty the fan sees:
 * 0 = pin permanently high = off, 255 = 99.6 %.
 * Fan input (ebm-papst R3G190-RC05-03 product data sheet p. 4): PWM 1-10 kHz, 100 % = maximum speed, 10 % = minimum
 * speed, below 10 % the fan stands (the fan averages internally). So a running fan never gets less than
 * CFG_FAN_MIN_OUTPUT (31 = 12 %; the original does not go below 30 of 250), and "off" is duty 0.
 * PWM: TCA0 in split mode on PORTF (PORTMUX TCA0 -> PORTF), high byte counter, CLK_PER / 16 = 1.5 MHz, period 256 ->
 * 5.86 kHz. WO4 (PF4, HCMP1) = supply, WO5 (PF5, HCMP2) = exhaust. 8 bit is all TCA0 offers on these pins: PF4/PF5
 * are outputs of the split mode only (16-bit mode drives PF0-PF2, which are J9 and SDA).
 *
 * Tacho: open collector, 1 pulse per revolution (ebm-papst R3G190-RC05-03 operating instructions; the original
 * computes rpm = 60 * f_clock / period too). PA0 (exhaust) / PA1 (supply) -> event channels 0/1 -> TCB0/TCB1 in
 * frequency measurement mode. Their clock comes from TCA1, which only runs as prescaler (CLK_PER / 64 = 375 kHz) and
 * is independent of the PWM frequency: 16 bit covers 175 ms (343 rpm); slower periods are counted with the overflow
 * interrupt.
 */
#include "fan.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>

#define TICK_HZ 375000UL
#define RPM_MAX 5500u /* the original firmware treats > 5500 rpm as implausible */

typedef struct {
    uint32_t sum;    /* ticks of the captured periods */
    uint8_t count;   /* captured periods */
    uint8_t ovf;     /* overflows since the last capture */
} tacho_acc;

static volatile tacho_acc acc[2];
static uint16_t rpm[2];
static uint32_t last_pulse_ms[2];
static uint8_t out[2];

static inline void tacho_isr(uint8_t i, TCB_t *tcb)
{
    uint8_t flags = tcb->INTFLAGS;
    if (flags & TCB_OVF_bm) {
        tcb->INTFLAGS = TCB_OVF_bm;
        if (acc[i].ovf < 255)
            acc[i].ovf++;
    }
    if (flags & TCB_CAPT_bm) {
        uint16_t c = tcb->CCMP; /* clears CAPT */
        if (acc[i].ovf <= 6) {  /* <= 1.2 s period, else just restart */
            uint32_t period = ((uint32_t)acc[i].ovf << 16) + c;
            if (period > (TICK_HZ * 60u) / RPM_MAX) { /* ignore glitches above the plausible speed */
                acc[i].sum += period;
                if (acc[i].count < 255)
                    acc[i].count++;
            }
        }
        acc[i].ovf = 0;
    }
}

ISR(TCB0_INT_vect) { tacho_isr(FAN_EXHAUST, &TCB0); }
ISR(TCB1_INT_vect) { tacho_isr(FAN_SUPPLY, &TCB1); }

static void tcb_freq_init(TCB_t *tcb)
{
    tcb->CTRLB = TCB_CNTMODE_FRQ_gc;
    tcb->EVCTRL = TCB_CAPTEI_bm | TCB_FILTER_bm; /* rising edge, digital noise filter */
    tcb->INTCTRL = TCB_CAPT_bm | TCB_OVF_bm;
    tcb->CTRLA = TCB_CLKSEL_TCA1_gc | TCB_ENABLE_bm;
}

void fan_init(void)
{
    /* PWM */
    PORTMUX.TCAROUTEA = (PORTMUX.TCAROUTEA & (uint8_t)~PORTMUX_TCA0_gm) | PORTMUX_TCA0_PORTF_gc;
    PORTF.PIN4CTRL = PORT_INVEN_bm; /* inverting MOSFET stage: logical 0 = pin high = fan off */
    PORTF.PIN5CTRL = PORT_INVEN_bm;
    PORTF.OUTCLR = PIN4_bm | PIN5_bm;
    PORTF.DIRSET = PIN4_bm | PIN5_bm;
    TCA0.SPLIT.CTRLD = TCA_SPLIT_SPLITM_bm;
    TCA0.SPLIT.HPER = 255;
    TCA0.SPLIT.HCMP1 = 0;
    TCA0.SPLIT.HCMP2 = 0;
    TCA0.SPLIT.CTRLB = TCA_SPLIT_HCMP1EN_bm | TCA_SPLIT_HCMP2EN_bm; /* WO4, WO5 only (WO3 = PF3 is SCL of TWI1) */
    TCA0.SPLIT.CTRLA = TCA_SPLIT_CLKSEL_DIV16_gc | TCA_SPLIT_ENABLE_bm; /* 5.86 kHz */

    /* Tacho: TCA1 is only the prescaler of TCB0/TCB1 (no outputs, no interrupts) */
    TCA1.SINGLE.PER = 0xFFFF;
    TCA1.SINGLE.CTRLA = TCA_SINGLE_CLKSEL_DIV64_gc | TCA_SINGLE_ENABLE_bm;
    PORTA.DIRCLR = PIN0_bm | PIN1_bm;
    EVSYS.CHANNEL0 = EVSYS_CHANNEL0_PORTA_PIN0_gc;
    EVSYS.CHANNEL1 = EVSYS_CHANNEL1_PORTA_PIN1_gc;
    EVSYS.USERTCB0CAPT = EVSYS_USER_CHANNEL0_gc;
    EVSYS.USERTCB1CAPT = EVSYS_USER_CHANNEL1_gc;
    tcb_freq_init(&TCB0);
    tcb_freq_init(&TCB1);
}

void fan_set_output(uint8_t fan, uint8_t value)
{
    out[fan] = value;
    /* Split mode counts down; the (logical) output is high while CNT < CMP -> fan duty = CMP / 256, 255 -> 99.6 %.
     * 0 keeps the logical output low, that is the inverted pin permanently high: fan off. */
    if (fan == FAN_EXHAUST)
        TCA0.SPLIT.HCMP2 = value;
    else
        TCA0.SPLIT.HCMP1 = value;
}

uint8_t fan_get_output(uint8_t fan) { return out[fan]; }

uint16_t fan_rpm(uint8_t fan) { return rpm[fan]; }

void fan_tacho_task(uint32_t now_ms)
{
    for (uint8_t i = 0; i < 2; i++) {
        uint32_t sum;
        uint8_t n;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE)
        {
            sum = acc[i].sum;
            n = acc[i].count;
            acc[i].sum = 0;
            acc[i].count = 0;
        }
        if (n && sum) {
            uint32_t r = (TICK_HZ * 60u * n) / sum;
            /* light smoothing: half old, half new */
            rpm[i] = rpm[i] ? (uint16_t)((rpm[i] + r) / 2u) : (uint16_t)r;
            last_pulse_ms[i] = now_ms;
        } else if ((uint32_t)(now_ms - last_pulse_ms[i]) > 1500u) {
            rpm[i] = 0;
        }
    }
}
