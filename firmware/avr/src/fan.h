#ifndef FAN_H
#define FAN_H

#include <stdint.h>

enum { FAN_EXHAUST = 0, FAN_SUPPLY = 1 };

void fan_init(void);
void fan_set_output(uint8_t fan, uint8_t value); /* 0..255 = 0..~10 V at the fan input */
uint8_t fan_get_output(uint8_t fan);
/* Measured speed, updated by fan_tacho_task(); 0 when no pulse for > 1.5 s. */
uint16_t fan_rpm(uint8_t fan);
/* Call every ~250 ms: computes rpm from the captured tacho periods. */
void fan_tacho_task(uint32_t now_ms);

#endif
