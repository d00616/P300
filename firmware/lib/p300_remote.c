#include "p300_remote.h"

#include <string.h>

#define T_UNKNOWN (-32768)

void p300_remote_init(p300_remote *r, uint8_t level, uint32_t now_min)
{
    uint8_t programs[P300_PROGRAMS][P300_PROG_SIZE];
    memcpy(programs, r->programs, sizeof programs); /* programs are loaded by the platform before or after */
    memset(r, 0, sizeof *r);
    memcpy(r->programs, programs, sizeof programs);
    r->level = level;
    r->saved_level = level;
    r->program = -1;
    r->standby_h = 2; /* the remote control writes 2 when switching off ("2-hour standby", manual p. 13) */
    r->level_min = now_min;
}

static bool level_valid(uint8_t level) { return level <= 3 || level == P300_LEVEL_1F; }

bool p300_remote_set_level(p300_remote *r, uint8_t level, uint32_t now_min)
{
    if (!level_valid(level))
        return false;
    r->level = level;
    r->level_min = now_min;
    r->program = -1; /* original 0x10CE: setting the level by hand ends the program state */
    return true;
}

bool p300_remote_command(p300_remote *r, uint8_t cmd, int16_t t1_c10)
{
    r->command = cmd;
    switch (cmd) {
    case P300_CMD_CALIBRATE:
        return true;
    case P300_CMD_SUMMER_OFF:
        r->summer = false;
        break;
    case P300_CMD_SUMMER_ON: /* original: only with T1 >= 15 degC, otherwise the value is stored without effect */
        if (t1_c10 != T_UNKNOWN && t1_c10 >= P300_SUMMER_MIN_T1_C10)
            r->summer = true;
        break;
    case P300_CMD_COUNTDOWN_STOP:
        r->countdown_stop = true;
        break;
    case P300_CMD_SOS:
        r->sos = true;
        break;
    default:
        break; /* other values: no effect */
    }
    return false;
}

static bool program_empty(const uint8_t *p) { return p[P300_PROG_DAYS] == 0; }

void p300_remote_minute(p300_remote *r, uint8_t day_bit, uint8_t hour, uint8_t minute, int16_t t1_c10,
                        uint32_t now_min)
{
    /* standby (level 0) ends after Reg 42 hours, then level 2 */
    if (r->level == 0 && (uint32_t)(now_min - r->level_min) >= (uint32_t)r->standby_h * 60u) {
        r->level = P300_STANDBY_RETURN_LEVEL;
        r->level_min = now_min;
    }
    /* summer mode ends below 14 degC and the unit returns to level 2 (manual p. 13) */
    if (r->summer && t1_c10 != T_UNKNOWN && t1_c10 < P300_SUMMER_END_T1_C10) {
        r->summer = false;
        r->level = 2;
        r->level_min = now_min;
    }
    /* level 3 by hand falls back to level 2 after 240 min (original 0x1A92-0x1AC1, XDATA 0x0143): counts only while
     * no timer program and no J8 input sets the level; any other level or source in a minute resets the count.
     * Pressing level 3 again does not restart it (the original neither). */
    if (r->level == 3 && r->program < 0 && !r->ext_source) {
        if (!r->l3_left) {
            r->l3_left = P300_LEVEL3_MAX_MIN;
        } else if (!--r->l3_left) {
            r->level = 2;
            r->saved_level = 2;
            r->level_min = now_min;
        }
    } else {
        r->l3_left = 0;
    }
    /* timer programs, original 0x31E5: start or end exactly at the current minute on a set day. Unlike the original
     * (which skips a program whose end is not after its start, 0x31F3-0x320A), a program over midnight runs: it
     * starts on a set day and ends on the following day. A program with the same start and end time is skipped.
     * When the running program ends in the minute another one starts (19:00-20:00 level 3, then 20:00-06:10 level 1),
     * the running one ends first and the next one starts from the level before it; until 12.12.2026 neither happened
     * and the unit stayed at level 3. */
    uint8_t prev_day = (uint8_t)(day_bit == 1 ? 64 : day_bit >> 1); /* Monday = 1 ... Sunday = 64 */
    int8_t start = -1;
    bool end_running = false;
    for (uint8_t i = 0; i < P300_PROGRAMS; i++) {
        const uint8_t *p = r->programs[i];
        int16_t s = (int16_t)(p[P300_PROG_START_H] * 60 + p[P300_PROG_START_M]);
        int16_t e = (int16_t)(p[P300_PROG_END_H] * 60 + p[P300_PROG_END_M]);
        if (s == e)
            continue;
        if ((p[P300_PROG_DAYS] & day_bit) && p[P300_PROG_START_H] == hour && p[P300_PROG_START_M] == minute)
            start = (int8_t)i;
        if ((p[P300_PROG_DAYS] & (e < s ? prev_day : day_bit)) && p[P300_PROG_END_H] == hour &&
            p[P300_PROG_END_M] == minute && i == r->program)
            end_running = true;
    }
    if (end_running) {
        r->level = r->saved_level;
        r->level_min = now_min;
        r->program = -1;
    }
    if (start >= 0) {
        if (r->program < 0)
            r->saved_level = r->level; /* save only if no program runs yet (overlapping programs keep it) */
        uint8_t lv = r->programs[start][P300_PROG_LEVEL];
        if (level_valid(lv)) {
            r->level = lv;
            r->level_min = now_min;
        }
        r->program = start;
    }
    /* the running program was deleted or lost its days: back to the saved level (original 0x329A) */
    if (r->program >= 0 && program_empty(r->programs[r->program])) {
        r->level = r->saved_level;
        r->level_min = now_min;
        r->program = -1;
    }
}

bool p300_remote_resume(p300_remote *r, uint8_t day_bit, uint8_t hour, uint8_t minute, uint32_t now_min)
{
    if (!day_bit || r->program >= 0)
        return false;
    uint8_t prev_day = (uint8_t)(day_bit == 1 ? 64 : day_bit >> 1);
    int16_t n = (int16_t)(hour * 60 + minute);
    for (uint8_t i = 0; i < P300_PROGRAMS; i++) {
        const uint8_t *p = r->programs[i];
        int16_t s = (int16_t)(p[P300_PROG_START_H] * 60 + p[P300_PROG_START_M]);
        int16_t e = (int16_t)(p[P300_PROG_END_H] * 60 + p[P300_PROG_END_M]);
        bool on;
        if (e > s)
            on = (p[P300_PROG_DAYS] & day_bit) && n >= s && n < e;
        else if (e < s) /* over midnight */
            on = ((p[P300_PROG_DAYS] & day_bit) && n >= s) || ((p[P300_PROG_DAYS] & prev_day) && n < e);
        else
            on = false;
        if (on && level_valid(p[P300_PROG_LEVEL])) {
            r->saved_level = r->level;
            r->level = p[P300_PROG_LEVEL];
            r->level_min = now_min;
            r->program = (int8_t)i;
            return true;
        }
    }
    return false;
}

void p300_remote_write_programs(p300_remote *r, uint8_t offset, const uint8_t *vals, uint8_t n, uint32_t now_min)
{
    uint8_t *bytes = &r->programs[0][0];
    for (uint8_t i = 0; i < n && (uint16_t)offset + i < sizeof r->programs; i++)
        bytes[offset + i] = vals[i];
    if (r->program >= 0 && program_empty(r->programs[r->program])) {
        r->level = r->saved_level;
        r->level_min = now_min;
        r->program = -1;
    }
}

uint8_t p300_remote_fan_level(const p300_remote *r, uint32_t now_min)
{
    if (r->level == P300_LEVEL_1F) /* 36 min level 1, 24 min off */
        return (uint32_t)(now_min - r->level_min) % P300_1F_CYCLE_MIN < P300_1F_ON_MIN ? 1 : 0;
    return r->level;
}

uint16_t p300_remote_standby_left(const p300_remote *r, uint32_t now_min)
{
    if (r->level != 0)
        return 0;
    uint32_t total = (uint32_t)r->standby_h * 60u, used = now_min - r->level_min;
    return used >= total ? 0 : (uint16_t)(total - used);
}
