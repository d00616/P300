/*
 * TWI host driver for TWI0 (PA2 SDA / PA3 SCL) and TWI1 (PF2 SDA / PF3 SCL), 100 kHz, polled.
 * External pull-ups 4.7k at every connector (hardware/mainboard.py).
 */
#include "twi.h"

#include <avr/io.h>
#include <util/delay.h>

#define FSCL 100000UL
/* f_SCL = F_CPU / (10 + 2 * BAUD + F_CPU * t_rise); t_rise ~ 1 us with the ribbon cables */
#define TWI_BAUD_VAL ((uint8_t)((F_CPU / FSCL - 10UL - (F_CPU / 1000000UL)) / 2UL))
#define SPIN_LIMIT 60000UL /* ~ 5 ms at 24 MHz per wait */

static uint16_t errors[2];

static TWI_t *dev(uint8_t bus) { return bus == TWI_BUS0 ? &TWI0 : &TWI1; }

void twi_init(uint8_t bus)
{
    TWI_t *t = dev(bus);
    t->MCTRLA = 0;
    t->MBAUD = TWI_BAUD_VAL;
    t->MCTRLA = TWI_ENABLE_bm;
    t->MSTATUS = TWI_BUSSTATE_IDLE_gc;
}

static uint8_t wait_flag(TWI_t *t, uint8_t mask)
{
    uint32_t n = SPIN_LIMIT;
    while (!(t->MSTATUS & mask)) {
        if (!--n)
            return TWI_TIMEOUT;
    }
    uint8_t s = t->MSTATUS;
    if (s & TWI_ARBLOST_bm)
        return TWI_ARBLOST;
    if (s & TWI_BUSERR_bm)
        return TWI_BUSERR;
    return TWI_OK;
}

static void stop(TWI_t *t) { t->MCTRLB = TWI_MCMD_STOP_gc; }

uint8_t twi_xfer(uint8_t bus, uint8_t addr, const uint8_t *w, uint8_t wlen, uint8_t *r, uint8_t rlen)
{
    TWI_t *t = dev(bus);
    uint8_t st;

    if (wlen || !rlen) {
        t->MADDR = (uint8_t)(addr << 1);
        if ((st = wait_flag(t, TWI_WIF_bm)))
            goto fail;
        if (t->MSTATUS & TWI_RXACK_bm) {
            st = TWI_NACK;
            goto fail;
        }
        for (uint8_t i = 0; i < wlen; i++) {
            t->MDATA = w[i];
            if ((st = wait_flag(t, TWI_WIF_bm)))
                goto fail;
            if (t->MSTATUS & TWI_RXACK_bm) {
                st = TWI_NACK;
                goto fail;
            }
        }
        if (!rlen) {
            stop(t);
            return TWI_OK;
        }
    }
    /* read phase: (repeated) start with read bit */
    t->MADDR = (uint8_t)((addr << 1) | 1u);
    if ((st = wait_flag(t, TWI_RIF_bm | TWI_WIF_bm)))
        goto fail;
    if (t->MSTATUS & TWI_RXACK_bm) { /* address NACK sets WIF */
        st = TWI_NACK;
        goto fail;
    }
    for (uint8_t i = 0; i < rlen; i++) {
        if (i) {
            t->MCTRLB = TWI_MCMD_RECVTRANS_gc; /* ACK previous byte, receive next */
            if ((st = wait_flag(t, TWI_RIF_bm)))
                goto fail;
        }
        r[i] = t->MDATA;
    }
    t->MCTRLB = TWI_ACKACT_NACK_gc | TWI_MCMD_STOP_gc;
    return TWI_OK;

fail:
    if (st != TWI_NACK)
        errors[bus]++;
    stop(t);
    if (st == TWI_TIMEOUT || st == TWI_BUSERR || st == TWI_ARBLOST)
        twi_recover(bus);
    return st;
}

void twi_recover(uint8_t bus)
{
    PORT_t *port = bus == TWI_BUS0 ? &PORTA : &PORTF;
    uint8_t sda = bus == TWI_BUS0 ? PIN2_bm : PIN2_bm;
    uint8_t scl = bus == TWI_BUS0 ? PIN3_bm : PIN3_bm;
    TWI_t *t = dev(bus);
    t->MCTRLA = 0; /* release the pins to the port */
    port->OUTCLR = scl | sda;
    port->DIRCLR = sda;
    for (uint8_t i = 0; i < 9; i++) { /* open drain emulation: drive low / release */
        port->DIRSET = scl;
        _delay_us(5);
        port->DIRCLR = scl;
        _delay_us(5);
    }
    /* stop condition: SDA low -> high while SCL high */
    port->DIRSET = sda;
    _delay_us(5);
    port->DIRCLR = sda;
    _delay_us(5);
    twi_init(bus);
}

uint16_t twi_error_count(uint8_t bus) { return errors[bus]; }
