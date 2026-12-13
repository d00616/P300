#ifndef SYSTICK_H
#define SYSTICK_H

#include <stdbool.h>
#include <stdint.h>

void systick_init(void);
uint32_t millis(void);

/* true once "now" has reached "deadline" (wrap-safe for intervals < 24 days) */
static inline bool time_reached(uint32_t now, uint32_t deadline) { return (int32_t)(now - deadline) >= 0; }

#endif
