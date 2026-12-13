#include "board.h"

#include <avr/cpufunc.h>
#include <util/delay.h>

void board_init(void)
{
    /* 24 MHz internal oscillator (factory calibrated). Default after reset is 4 MHz. */
    _PROTECTED_WRITE(CLKCTRL.OSCHFCTRLA, CLKCTRL_FRQSEL_24M_gc);
    _PROTECTED_WRITE(CLKCTRL.MCLKCTRLB, 0); /* no prescaler */

    /* Drivers: outputs, all off. The ULN2003A input pull-downs already hold them off before this point. */
    DRV_PORT.OUTCLR = DRV_ALL_bm;
    DRV_PORT.DIRSET = DRV_ALL_bm;

    LED_RUN_PORT.OUTCLR = LED_RUN_bm;
    LED_RUN_PORT.DIRSET = LED_RUN_bm;
    led_run_pwm_init();
    LED_FAULT_PORT.OUTCLR = LED_FAULT_bm;
    LED_FAULT_PORT.DIRSET = LED_FAULT_bm;

    IRQ_PORT.OUTCLR = IRQ_bm;
    IRQ_PORT.DIRSET = IRQ_bm;

    /* TCA9548A reset: drive high (released); the pull-up keeps it high anyway */
    TCA_RST_PORT.OUTSET = TCA_RST_bm;
    TCA_RST_PORT.DIRSET = TCA_RST_bm;

    /* Analog pins: disable the digital input buffer (less leakage, no crossbar current at mid levels) */
    PORTE.PIN0CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTE.PIN1CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTE.PIN2CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTE.PIN3CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTD.PIN1CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTD.PIN2CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTD.PIN3CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTD.PIN4CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTD.PIN5CTRL = PORT_ISC_INPUT_DISABLE_gc;
    PORTD.PIN6CTRL = PORT_ISC_INPUT_DISABLE_gc; /* DAC output */

    /* SW1 on PB5: pull-up, pressed = low. Unused PB1-PB4: pull-up so they do not float */
    PORTB.PIN2CTRL = PORT_PULLUPEN_bm;
    PORTB.PIN1CTRL = PORT_PULLUPEN_bm;
    PORTB.PIN3CTRL = PORT_PULLUPEN_bm;
    PORTB.PIN4CTRL = PORT_PULLUPEN_bm;
    PORTB.PIN5CTRL = PORT_PULLUPEN_bm;
    PORTC.PIN3CTRL = PORT_PULLUPEN_bm;
    /* PA2/PA3 (TWI0) unused since both SDP810 sit behind the TCA9548A (hardware 14.11.2026): pull-up */
    PORTA.PIN2CTRL = PORT_PULLUPEN_bm;
    PORTA.PIN3CTRL = PORT_PULLUPEN_bm;

    /* J9 UART pins: TX idle high, RX input (USART2 is set up by the remote-control module) */
    PORTF.OUTSET = J9_TX_bm;
    PORTF.DIRSET = J9_TX_bm;
    PORTF.DIRCLR = J9_RX_bm;

    /* J15 IO: input with pull-up until the XIAO configures it */
    IO_PORT.DIRCLR = IO_bm;
    IO_PINCTRL = PORT_PULLUPEN_bm;
}

void drv_set(uint8_t mask, bool on)
{
    if (on)
        DRV_PORT.OUTSET = mask;
    else
        DRV_PORT.OUTCLR = mask;
}

bool drv_get(uint8_t mask) { return (DRV_PORT.OUT & mask) != 0; }

/* Run LED (green, PA7) dimmed with hardware PWM: TCD0 WOD (DS40002183, I/O multiplexing, pin 3 = PA7 "0,WOD").
 * One-ramp mode, 24 MHz / 32 = 750 kHz, TOP 749 -> 1 kHz. WOD shows waveform B (CTRLC.CMPDSEL), which is high from
 * CMPBSET to CMPBCLR. On: CMPBSET = TOP / 2 (50 %); off: CMPBSET above TOP, so B is never set. Only WOD is enabled
 * (FAULTCTRL.CMPDEN): PA4/PA5 (UART) and PA6 (IRQ) stay normal port pins. R91 is 100 Ohm for this (user 14.11.2026). */
#define LED_PWM_TOP 749u
#define LED_PWM_OFF 0x0FFFu

void led_run_pwm_init(void)
{
    TCD0.CTRLB = TCD_WGMODE_ONERAMP_gc;
    TCD0.CTRLC = TCD_CMPDSEL_bm;
    TCD0.CMPASET = 0;
    TCD0.CMPACLR = 0;
    TCD0.CMPBSET = LED_PWM_OFF;
    TCD0.CMPBCLR = LED_PWM_TOP;
    _PROTECTED_WRITE(TCD0.FAULTCTRL, TCD_CMPDEN_bm);
    while (!(TCD0.STATUS & TCD_ENRDY_bm)) {
    }
    TCD0.CTRLA = TCD_CLKSEL_OSCHF_gc | TCD_CNTPRES_DIV32_gc | TCD_SYNCPRES_DIV1_gc | TCD_ENABLE_bm;
}

void led_run(bool on)
{
    static uint16_t current = LED_PWM_OFF;
    uint16_t set = on ? (LED_PWM_TOP + 1u) / 2u : LED_PWM_OFF;
    if (current == set)
        return;
    current = set;
    while (!(TCD0.STATUS & TCD_CMDRDY_bm)) { /* previous synchronisation still running */
    }
    TCD0.CMPBSET = set;
    TCD0.CTRLE = TCD_SYNCEOC_bm; /* take over at the end of the current cycle */
}

void led_fault(bool on)
{
    if (on)
        LED_FAULT_PORT.OUTSET = LED_FAULT_bm;
    else
        LED_FAULT_PORT.OUTCLR = LED_FAULT_bm;
}

void irq_line(bool on)
{
    if (on)
        IRQ_PORT.OUTSET = IRQ_bm;
    else
        IRQ_PORT.OUTCLR = IRQ_bm;
}

bool frst_button(void)
{
    /* debounced: 20 reads over 20 ms must all be low (SW1 held at power-up, like the reset button of the original) */
    for (uint8_t i = 0; i < 20; i++) {
        if (PORTB.IN & BTN_bm)
            return false;
        _delay_ms(1);
    }
    return true;
}

bool btn_down(void) { return !(PORTB.IN & BTN_bm); }

void tca_reset_pulse(void)
{
    TCA_RST_PORT.OUTCLR = TCA_RST_bm;
    _delay_us(10); /* TCA9548A: reset pulse >= 6 ns, recovery 0 ns; 10 us is plenty */
    TCA_RST_PORT.OUTSET = TCA_RST_bm;
    _delay_us(10);
}
