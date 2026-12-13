#ifndef TWI_H
#define TWI_H

#include <stdbool.h>
#include <stdint.h>

enum { TWI_BUS0 = 0, TWI_BUS1 = 1 }; /* TWI0: not connected; TWI1: TCA9548A (SDP810, RTC, sensor ports behind it) */

enum twi_status { TWI_OK = 0, TWI_NACK = 1, TWI_TIMEOUT = 2, TWI_BUSERR = 3, TWI_ARBLOST = 4 };

void twi_init(uint8_t bus);
/* Blocking transfer with a timeout of a few ms per byte: write wlen bytes, then (repeated start) read rlen bytes.
 * wlen = 0 and rlen = 0 is an address probe. */
uint8_t twi_xfer(uint8_t bus, uint8_t addr, const uint8_t *w, uint8_t wlen, uint8_t *r, uint8_t rlen);
/* Clocks a stuck bus free (9 SCL pulses + stop) and re-initialises the peripheral. */
void twi_recover(uint8_t bus);
uint16_t twi_error_count(uint8_t bus);

#endif
