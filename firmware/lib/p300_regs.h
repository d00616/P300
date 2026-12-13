/*
 * Register map of the original P300 mainboard (DTH-0003-0804-05) as seen by the remote control over Modbus RTU.
 * Shared by the AVR (J9 slave) and the ESP (gateway, import). Source: P300 repository docs/modbus.md
 * (bus captures, analysis of the original firmware).
 *
 * Byte address model of the original: every register holds one byte. Direct Modbus addresses 0x0000-0x03FF read
 * one byte per register (value in the low byte, high byte 0). Packed addresses 0x0400 ff. read two bytes per
 * register: 0x0400 + n -> bytes 2n (high) and 2n + 1 (low). The remote control reads 0x0400/0x040C (Reg 0-47) and
 * 0x0408 (Reg 16-39), the radio address directly at 0x0005, and writes with function 0x10.
 */
#ifndef P300_REGS_H
#define P300_REGS_H

#include <stdint.h>

#define P300_SLAVE_ADDR 1
#define P300_REGS 48               /* Reg 0-47: the block the remote control polls */
#define P300_PACKED_BASE 0x0400u

enum p300_reg {
    P300_REG_LEVEL = 0,            /* 0 off (standby), 1-3, 9 = level 1F */
    P300_REG_BASE_FLOW = 1,        /* x 10 m3/h */
    P300_REG_WEEKDAY = 2,          /* bit mask, Monday = 0x01 ... Sunday = 0x40 */
    P300_REG_HOUR = 3,
    P300_REG_MINUTE = 4,
    P300_REG_RADIO_HI = 5,         /* radio address, the remote control is paired with it */
    P300_REG_RADIO_LO = 6,
    P300_REG_COMMAND = 7,          /* see p300_cmd */
    P300_REG_VARIANT = 12,         /* never written: resets the original */
    P300_REG_FIREPLACE = 13,       /* 0 none, 1 fireplace (remote control), 4 factory default */
    P300_REG_BYPASS_TMAX = 14,     /* degC */
    P300_REG_BYPASS_TMIN = 15,     /* degC */
    P300_REG_T1 = 16,              /* T1-T4: degC, int8 */
    P300_REG_FLOW_EXHAUST = 20,    /* x 2 m3/h */
    P300_REG_FLOW_SUPPLY = 21,
    P300_REG_CAL_POINT = 22,
    P300_REG_MESSAGE = 23,         /* message code shown by the remote control, see P300_MSG_* */
    P300_REG_HEATER_V = 24,        /* pre-heater control voltage, V */
    P300_REG_CAL_STATUS = 25,      /* 0 not calibrated, 1 requested, 2 initial running, 3 calibrated, 4 weekly running,
                                    * 6 initial failed */
    P300_REG_STATE = 26,           /* see p300_state */
    P300_REG_BYPASS_PROG = 30,     /* bit 7: bypass not closed; low 7 bits 0x32 while a timer program runs, else 0x7F */
    P300_REG_RPM1 = 33,            /* 33/34 extract fan rpm, big endian */
    P300_REG_RPM2 = 35,            /* 35/36 supply fan rpm */
    P300_REG_COUNTDOWN = 38,       /* 38/39 seconds */
    P300_REG_SERVICE = 40,         /* 40/41 service countdown, hours */
    P300_REG_STANDBY_H = 42,       /* standby duration after switching off, hours */
    P300_REG_REF1 = 43,            /* reference speed / 14 */
    P300_REG_REF2 = 44,
    P300_REG_HOURS = 45,           /* 45/46 operating hours (16 bit) */
    P300_REG_SERVICE_TEST = 47,    /* factory test / reset: never executed */
};

#define P300_LEVEL_1F 9
#define P300_1F_ON_MIN 36          /* level 1F: 36 min level 1, 24 min off (manual p. 13) */
#define P300_1F_CYCLE_MIN 60
#define P300_SERVICE_INTERVAL_H 9000u /* Reg 40/41 after a calibration of the original */

/* Reg 23 message codes of the original (function 0x247F). 0x90 confirmed with the remote control (filter symbol);
 * the others are set for fan fault (0x50) and further conditions not yet mapped to the displayed errors. */
#define P300_MSG_NONE 0x00
#define P300_MSG_FILTER 0x90       /* service countdown 0, or calibration speed > filter reference + 50 */
#define P300_LEVEL3_MAX_MIN 240 /* level 3 by hand: back to level 2 after this (original 0x1A92, XDATA 0x0143) */
#define P300_STANDBY_RETURN_LEVEL 2 /* after the standby the original starts again with level 2 */

/* Reg 7 commands (handler 0x1132 of the original firmware, complete) */
enum p300_cmd {
    P300_CMD_CALIBRATE = 0x01,
    P300_CMD_SUMMER_OFF = 0x20,
    P300_CMD_SUMMER_ON = 0x21,     /* only at T1 >= 15 degC */
    P300_CMD_COUNTDOWN_STOP = 0x60,
    P300_CMD_SOS = 0x80,
};
#define P300_SUMMER_MIN_T1_C10 150 /* summer mode only from T1 >= 15 degC */
#define P300_SUMMER_END_T1_C10 140 /* ends below 14 degC (manual: "sobald T1 darunter liegt") */

/* Reg 26 operating states */
enum p300_state {
    P300_ST_TEST = 0x01,
    P300_ST_NORMAL = 0x02,
    P300_ST_FROST = 0x05,
    P300_ST_CAL_INITIAL = 0x06,
    P300_ST_CAL_WEEKLY = 0x07,
    P300_ST_UNCALIBRATED = 0x08,
    P300_ST_LOCKED = 0x09,
    P300_ST_FROST_OFF = 0x0A,
    P300_ST_SOS = 0x0B,
    P300_ST_CAL_FAILED = 0x0C,
    P300_ST_SUPPLY_COLD = 0x14,
    P300_ST_OFF = 0x15,
    P300_ST_SUMMER = 0x16,
};

#define P300_REG30_CLOSED 0x7F
#define P300_REG30_PROGRAM 0x32
#define P300_REG30_NOT_CLOSED 0x80

/* Timer programs: byte address 0x0200 ff., 20 programs x 6 bytes, all 0 = empty */
#define P300_PROG_BASE 0x0200u
#define P300_PROGRAMS 20
#define P300_PROG_SIZE 6
enum p300_prog_field { P300_PROG_LEVEL, P300_PROG_DAYS, P300_PROG_START_H, P300_PROG_START_M, P300_PROG_END_H,
                       P300_PROG_END_M };

#endif
