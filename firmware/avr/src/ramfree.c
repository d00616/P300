/* Free RAM: at start the area between the end of the static data (__heap_start, no malloc in this firmware) and the
 * stack is filled with a pattern; the bytes never overwritten since are the smallest free RAM so far. */
#include "ramfree.h"

#include <avr/io.h>

#define PAINT 0xC5
extern uint8_t __heap_start;

__attribute__((naked, used, section(".init3"))) static void ram_paint(void)
{
    uint8_t *p = &__heap_start;
    uint8_t *end = (uint8_t *)SP - 16; /* stay below the stack in use */
    while (p < end)
        *p++ = PAINT;
}

uint16_t ram_free_min(void)
{
    const uint8_t *p = &__heap_start;
    uint16_t n = 0;
    while (p < (const uint8_t *)SP && *p == PAINT) {
        p++;
        n++;
    }
    return n;
}
