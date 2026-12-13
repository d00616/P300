/*
 * Taking over the data of an original mainboard (DTH-0003-0804-05): conversion of its register image (Reg 0-47) and
 * timer programs into the settings of the new board. Used by the ESP: the
 * XIAO reads the original in gateway mode, keeps the raw data as backup and imports them into an empty AVR later.
 */
#ifndef P300_IMPORT_H
#define P300_IMPORT_H

#include <stdbool.h>
#include <stdint.h>

#include "p300_regs.h"

#define P300_PROG_BYTES (P300_PROGRAMS * P300_PROG_SIZE) /* 120 */

/* One setting for CMD_SET_CONFIG (id = CFG_*, value in its unit) */
typedef struct {
    uint8_t id;
    int32_t value;
} p300_import_cfg;

typedef struct {
    uint8_t bits;                   /* MIGR_* (protocol.h): what was found valid in the image */
    p300_import_cfg cfg[8];         /* settings in this order: radio address, base flow, variant, T max, T min,
                                     * fireplace, standby hours (only the valid ones) */
    uint8_t n_cfg;
    uint16_t hours;                 /* MIGR_HOURS: operating hours, 16 bit as on the original */
    uint16_t service_left_h;        /* MIGR_SERVICE */
    uint16_t ref_exhaust, ref_supply; /* MIGR_REFERENCE: fan reference speeds in rpm */
} p300_import;

/* Converts Reg 0-47 (one byte each) of the original. Returns out->bits. */
uint8_t p300_import_regs(const uint8_t *reg, p300_import *out);

/* Cleans the 20 timer programs read from the original in place: invalid or unused ones (the original reads 0xFF)
 * become empty (all 0). Returns the number of programs in use. */
uint8_t p300_import_programs(uint8_t *prog);

/* true if no program is in use (days == 0 everywhere) */
bool p300_programs_empty(const uint8_t *prog);

#endif
