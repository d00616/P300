#ifndef ANALOG_H
#define ANALOG_H

#include <stdbool.h>
#include <stdint.h>

#include "board.h"
#include "ntc.h"

void analog_init(void);
/* Non-blocking: collects one conversion per call when ready and starts the next channel. */
void analog_task(void);
/* Filtered ADC pin voltage in mV (0..3300). */
uint16_t analog_pin_mv(uint8_t ch);
/* Filtered ratio pin voltage / VDD, 0..65535 */
uint16_t analog_ratio(uint8_t ch);
/* true once every channel has been converted at least a few times */
bool analog_ready(void);
int16_t analog_mcu_c10(void); /* die temperature, 0.1 degC, PROTO_INVALID_I16 until measured */
void analog_enable_io(bool on);


/* DAC0 on PD6 (heater 0-10 V via LM321 x3): 0..10000 mV at J8 pin 5 */
void dac_init(void);
void dac_set_out_mv(uint16_t mv);

#endif
