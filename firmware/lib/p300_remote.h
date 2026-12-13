/*
 * Behaviour of the original P300 mainboard towards the remote control: level with 1F and standby, Reg 7 commands,
 * the 20 timer programs. Portable C without hardware access; the platform calls it with the time (minutes) and
 * the outdoor temperature and applies the result (level, summer mode, SOS) to its own fan control.
 *
 * Sources: bus captures, original firmware (Reg 7 handler 0x1132, timer programs 0x31E5-0x32B3, state
 * function 0x0060-0x02BA), Pluggit manual p. 13 (1F, standby, summer mode).
 */
#ifndef P300_REMOTE_H
#define P300_REMOTE_H

#include <stdbool.h>
#include <stdint.h>

#include "p300_regs.h"

typedef struct {
    uint8_t level;           /* Reg 0: 0 (standby), 1-3, 9 (1F) */
    uint8_t saved_level;     /* level before the running timer program */
    int8_t program;          /* running timer program 0-19, -1 = none */
    uint8_t command;         /* last Reg 7 value (reads back) */
    uint8_t standby_h;       /* Reg 42 */
    bool summer;             /* summer mode: supply fan off */
    bool sos;                /* SOS: extract fan off, until restart */
    bool countdown_stop;     /* Reg 7 = 0x60 (no countdown on the new board, kept for read back) */
    uint32_t level_min;      /* minute counter when the level was last set (standby, 1F cycle) */
    uint8_t l3_left;         /* minutes until level 3 set by hand falls back to level 2, 0 = not counting */
    bool ext_source;         /* set by the platform before p300_remote_minute: J8 or another source sets the level */
    uint8_t programs[P300_PROGRAMS][P300_PROG_SIZE];
} p300_remote;

/* Initial state after power-up: level from the platform (e.g. its fallback level), no program, standby 2 h. */
void p300_remote_init(p300_remote *r, uint8_t level, uint32_t now_min);

/* Level written by the remote control (Reg 0) or the user. 0-3 or 9. Ends a running timer program like the original.
 * Returns false for an invalid value. */
bool p300_remote_set_level(p300_remote *r, uint8_t level, uint32_t now_min);

/* Reg 7 command. t1_c10: outdoor temperature in 0.1 degC (INT16_MIN if unknown). Returns true if the platform has to
 * start a calibration (P300_CMD_CALIBRATE). */
bool p300_remote_command(p300_remote *r, uint8_t cmd, int16_t t1_c10);

/* Called once per minute with the local time: runs the timer programs (exact start/end minute). day_bit: Monday =
 * 0x01 ... Sunday = 0x40. Also ends the standby and the summer mode when due, and lets level 3 set by hand fall back
 * to level 2 after P300_LEVEL3_MAX_MIN (also without a valid time). */
void p300_remote_minute(p300_remote *r, uint8_t day_bit, uint8_t hour, uint8_t minute, int16_t t1_c10,
                        uint32_t now_min);

/* After power-up (user 10.12.2026): if a timer program should be running at this time (it started before the power
 * came back), start it now as if at its start minute; the level before it is the one at power-up. Same day_bit /
 * hour / minute as p300_remote_minute. Returns true if a program was started. Own addition: the original only
 * starts programs at their exact start minute. */
bool p300_remote_resume(p300_remote *r, uint8_t day_bit, uint8_t hour, uint8_t minute, uint32_t now_min);

/* Writes timer program bytes (byte offset 0-119 from Reg 512). A program that loses its days while it runs ends. */
void p300_remote_write_programs(p300_remote *r, uint8_t offset, const uint8_t *vals, uint8_t n, uint32_t now_min);

/* Level the fans have to run now: 0-3 (standby and the off phase of 1F give 0). */
uint8_t p300_remote_fan_level(const p300_remote *r, uint32_t now_min);

/* Low 7 bits of Reg 30 */
static inline uint8_t p300_remote_reg30(const p300_remote *r) { return r->program >= 0 ? P300_REG30_PROGRAM : P300_REG30_CLOSED; }

/* Remaining standby minutes (0 if not in standby) */
uint16_t p300_remote_standby_left(const p300_remote *r, uint32_t now_min);

#endif
