/*
 * Breadcrumbs for crashes without a serial console (module inside the unit): the last mark is kept in RTC memory
 * over a reset; after the restart /api/info shows it with the reset reason. Mark values: high byte = place, low
 * bytes = detail (zigbee.c: 0x01 signal, 0x02 state task step, 0x03 report, 0x04 command).
 */
#pragma once

#include <stdint.h>

void crumb_init(void);           /* at start: keep the mark of the run before */
void crumb(uint32_t mark);
uint32_t crumb_before(void);     /* last mark of the run before the reset */
#include <stddef.h>
/* "panic":{pc, ra, cause, tval, sp, stack[]} of a panic in the run before, 0 = none (crumb.c) */
size_t crumb_panic_json(char *b, size_t max);
