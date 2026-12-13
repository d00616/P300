#ifndef SIGNAL_H
#define SIGNAL_H

#include <stdint.h>

void signal_init(void);
void signal_task(uint32_t now_ms, uint8_t state, uint32_t faults);
/* Beeps 'code' short tones (fault code), if the buzzer is enabled */
void signal_beep_code(uint8_t code);
/* Free pattern from the XIAO: count tones of on_ms, pauses of off_ms (ignores the buzzer enable setting) */
void signal_beep(uint8_t count, uint16_t on_ms, uint16_t off_ms);

#endif
