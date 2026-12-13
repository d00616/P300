/*
 * Fan level as shown to the user (web UI, API, MQTT): 0 off, 1 = 1F (moisture protection), 2-4 = level 1-3.
 * The register value 9 for 1F (Reg 0 of the original) stays internal.
 */
#ifndef P300_LEVEL_H
#define P300_LEVEL_H

#include <stdint.h>

#include "p300_regs.h"

#define P300_USER_LEVELS 5 /* 0-4 */

/* Reg 0 value -> user level; 0xFF for an unknown value */
static inline uint8_t p300_user_level(uint8_t reg)
{
    if (reg == 0)
        return 0;
    if (reg == P300_LEVEL_1F)
        return 1;
    if (reg >= 1 && reg <= 3)
        return (uint8_t)(reg + 1);
    return 0xFF;
}

/* user level -> Reg 0 value; 0xFF if out of range */
static inline uint8_t p300_reg_level(uint8_t user)
{
    if (user == 0)
        return 0;
    if (user == 1)
        return P300_LEVEL_1F;
    if (user <= 4)
        return (uint8_t)(user - 1);
    return 0xFF;
}

#endif
