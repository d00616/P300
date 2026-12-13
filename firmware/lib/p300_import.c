#include "p300_import.h"

#include <string.h>

#include "protocol.h"

static uint16_t u16(const uint8_t *reg, uint8_t i) { return (uint16_t)((uint16_t)reg[i] << 8 | reg[i + 1]); }
static bool set(uint8_t v) { return v != 0x00 && v != 0xFF; }

static void add(p300_import *o, uint8_t id, int32_t value)
{
    o->cfg[o->n_cfg].id = id;
    o->cfg[o->n_cfg].value = value;
    o->n_cfg++;
}

uint8_t p300_import_regs(const uint8_t *reg, p300_import *o)
{
    memset(o, 0, sizeof *o);
    o->bits = MIGR_FOUND;
    /* radio address, only a valid one (0x00/0xFF = none stored on the original) */
    if (set(reg[P300_REG_RADIO_HI]) && set(reg[P300_REG_RADIO_LO])) {
        add(o, CFG_RADIO_ADDR, u16(reg, P300_REG_RADIO_HI));
        o->bits |= MIGR_RADIO;
    }
    /* settings: base flow (x 10 m3/h), variant (0 AP300, 2 AP450), bypass T max / T min (degC), fireplace,
     * standby hours. The receiver range-checks each value (CMD_SET_CONFIG limits of the original). */
    uint8_t before = o->n_cfg;
    if (set(reg[P300_REG_BASE_FLOW]))
        add(o, CFG_BASE_FLOW, (int32_t)reg[P300_REG_BASE_FLOW] * 10);
    if (reg[P300_REG_VARIANT] == 0 || reg[P300_REG_VARIANT] == 2)
        add(o, CFG_VARIANT, reg[P300_REG_VARIANT] == 2 ? 1 : 0);
    if (set(reg[P300_REG_BYPASS_TMAX]))
        add(o, CFG_BYPASS_TMAX, (int32_t)reg[P300_REG_BYPASS_TMAX] * 10);
    if (set(reg[P300_REG_BYPASS_TMIN]))
        add(o, CFG_BYPASS_TMIN, (int32_t)reg[P300_REG_BYPASS_TMIN] * 10);
    if (reg[P300_REG_FIREPLACE] <= 4)
        add(o, CFG_FIREPLACE, reg[P300_REG_FIREPLACE]);
    if (set(reg[P300_REG_STANDBY_H]))
        add(o, CFG_STANDBY_H, reg[P300_REG_STANDBY_H]);
    if (o->n_cfg > before)
        o->bits |= MIGR_SETTINGS;
    /* operating hours (16 bit on the original; the XIAO corrects overflows with CMD_SET_HOURS) */
    uint16_t h = u16(reg, P300_REG_HOURS);
    if (h != 0xFFFF) {
        o->hours = h;
        o->bits |= MIGR_HOURS;
    }
    uint16_t left = u16(reg, P300_REG_SERVICE);
    if (left <= P300_SERVICE_INTERVAL_H) {
        o->service_left_h = left;
        o->bits |= MIGR_SERVICE;
    }
    /* fan reference speeds (Reg 43/44 = rpm / 14) as filter reference; the own calibration is still required */
    if (set(reg[P300_REG_REF1]) && set(reg[P300_REG_REF2])) {
        o->ref_exhaust = (uint16_t)(reg[P300_REG_REF1] * 14u);
        o->ref_supply = (uint16_t)(reg[P300_REG_REF2] * 14u);
        o->bits |= MIGR_REFERENCE;
    }
    return o->bits;
}

uint8_t p300_import_programs(uint8_t *prog)
{
    uint8_t used = 0;
    for (uint8_t i = 0; i < P300_PROGRAMS; i++) {
        uint8_t *q = prog + i * P300_PROG_SIZE;
        uint8_t lv = q[P300_PROG_LEVEL];
        if (q[P300_PROG_DAYS] == 0 || (q[P300_PROG_DAYS] & 0x80) || !(lv <= 3 || lv == P300_LEVEL_1F) ||
            q[P300_PROG_START_H] > 23 || q[P300_PROG_START_M] > 59 || q[P300_PROG_END_H] > 23 ||
            q[P300_PROG_END_M] > 59)
            memset(q, 0, P300_PROG_SIZE);
        else
            used++;
    }
    return used;
}

bool p300_programs_empty(const uint8_t *prog)
{
    for (uint8_t i = 0; i < P300_PROGRAMS; i++)
        if (prog[i * P300_PROG_SIZE + P300_PROG_DAYS])
            return false;
    return true;
}
