/*
 * Serial protocol between U7 (AVR128DA48) and the XIAO ESP32-C6.
 * This header is the contract for both sides; it only contains definitions and builds on any C compiler.
 * Human-readable description: firmware/avr/PROTOCOL.md (keep both in sync).
 *
 * Link: UART 1 Mbit/s 8N1, AVR TX = PA4 -> XIAO D7, AVR RX = PA5 <- XIAO D6 (1k series resistors on both lines).
 *
 * Frame:  0xA5 | LEN | TYPE | SEQ | PAYLOAD[LEN] | CRC16 (low byte first)
 *         CRC-16/CCITT-FALSE over LEN, TYPE, SEQ and PAYLOAD. LEN <= PROTO_MAX_PAYLOAD.
 *         All multi-byte fields are little endian. Temperatures in 0.01 degC, pressures in mPa (0.001 Pa).
 *         A receiver drops a partial frame after PROTO_INTERBYTE_TIMEOUT_MS of silence and resynchronises on 0xA5.
 *
 * Roles: the AVR is the controller. It runs the base function on its own like the original mainboard (level set by
 * the remote control or the user, 1F, standby, 20 timer programs, summer mode, bypass, frost protection, weekly
 * calibration from the RTC, all safety functions). The XIAO extends it: it may request a level for a limited time
 * (demand control from sensors), change settings and programs, read and write the P300 register model like the
 * remote control, and it receives all measurements. Safety functions always win. If the XIAO goes silent, its
 * request expires and the AVR continues on its own.
 *
 * Direction: TYPE < 0x80 = command XIAO -> AVR, TYPE >= 0x80 = message AVR -> XIAO.
 * Every command is answered with MSG_ACK (same SEQ in ref_seq). Messages from the AVR carry their own
 * running SEQ; the XIAO does not acknowledge them. Measurements are pushed as soon as they are available.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>

#define PROTO_VERSION 11 /* 2: MSG_INFO hours; 3: migration, backup; 4: bypass safety; 5: timer programs as on the
                                * original, P300 register access, remote control state in MSG_STATUS;
                                * 6: CMD_GET_CONFIG_ALL, settings_crc in MSG_STATUS;
                                * 7: CO2 baseline and demand control in the AVR (MSG_CO2*, CMD_CO2_*, CFG_CO2_*,
                                *    LEVEL_SRC_CO2); demand as flow, night mode, pre-ventilation, bedroom estimate
                                *    (CFG_CTRL_FUNCS, CMD_CTRL_DISABLE, CMD_REQUEST_FLOW); settings stored as 16 bit;
                                * 8: J7 zero point at standstill (MSG_PRESSURE j7_zero_*), calibration rest step;
                                * 9: CFG_SENSOR_MAP, CFG_REMOTE_VIEW, AVR die temperature in MSG_ANALOG;
                                * 10: demand mode (CFG_DEMAND, profiles, MSG_DEMAND, CMD_DEMAND_CO2), CMD_SET_FLOW,
                                *     bypass dew point and goal; night mode / pre-ventilation / bedroom removed;
                                * 11: their config values removed and the rest renumbered (45-77), MSG_CO2 without
                                *     need_flow / room_ppm, CMD_GET_CONFIG_META */
/* Optional functions the original firmware does not have. Off in the released builds (user 13.12.2026: a ventilation
 * mode the manufacturer does not offer is a safety question, e.g. with a fireplace). Build AVR and XIAO with the same
 * setting: make KINDLE=1 (firmware/avr) and idf.py -DP300_KINDLE=1 build (firmware/esp).
 *   P300_KINDLE: kindling aid, extract fan off and supply at least level 2 for CFG_KINDLE_MIN minutes (like the SOS
 *                mode of the original, which runs until a restart and is "only after consulting Pluggit"). */
#ifndef P300_KINDLE
#define P300_KINDLE 0
#endif

#define PROTO_SYNC 0xA5
#define PROTO_MAX_PAYLOAD 200
#define PROTO_INTERBYTE_TIMEOUT_MS 5
#define PROTO_INVALID_I16 ((int16_t)0x8000) /* value not available (sensor missing or faulty) */
#define PROTO_INVALID_I32 ((int32_t)0x80000000L)
#define PROTO_INVALID_U16 0xFFFFu

#define PROTO_PACKED __attribute__((packed))

/* ---------------------------------------------------------------- commands (XIAO -> AVR) */
enum proto_cmd {
    CMD_PING = 0x01,              /* keeps the link alive; send at least every few seconds */
    CMD_GET_INFO = 0x02,          /* -> MSG_INFO */
    CMD_GET_STATUS = 0x03,        /* -> MSG_STATUS and all current measurements */
    CMD_SET_LEVEL = 0x10,         /* cmd_set_level: level request from the XIAO with duration */
    CMD_CLEAR_LEVEL = 0x16,       /* drop the XIAO level request, back to the remote control level / programs */
    CMD_P300_WRITE = 0x17,        /* cmd_p300_write: write registers of the P300 model exactly like the remote control
                                   * (e.g. Reg 0 = 9 for level 1F, Reg 7 = 0x21 summer mode, Reg 42 standby hours) */
    CMD_P300_READ = 0x18,         /* cmd_p300_read -> MSG_P300_REGS (byte addresses of the original model) */
    CMD_SET_BYPASS_MODE = 0x11,   /* cmd_set_bypass_mode */
    CMD_SET_OUTPUT = 0x12,        /* cmd_set_output */
    CMD_SET_IO = 0x13,            /* cmd_set_io */
    CMD_BUZZER = 0x14,            /* cmd_buzzer */
    CMD_FAN_MANUAL = 0x15,        /* cmd_fan_manual (test mode with the housing open, expires after 10 min): needs a
                                   * pressure source (else RES_NO_HARDWARE); ends with EV_MANUAL_CLOSED as soon as a
                                   * pressure above 8 Pa shows that the housing is closed */
    CMD_START_CALIBRATION = 0x20, /* cmd_start_calibration */
    CMD_ABORT_CALIBRATION = 0x21,
    CMD_CLEAR_FAULTS = 0x22,      /* clears latched faults (fan lockout, calibration failure) */
    CMD_FILTER_CHANGED = 0x23,    /* next successful calibration also becomes the new filter reference */
    CMD_SET_HOURS = 0x24,         /* cmd_set_hours: restore / correct operating hours and service countdown */
    CMD_GET_CAL_DATA = 0x25,      /* -> MSG_CAL_DATA (backup of the calibration on the XIAO) */
    CMD_SET_CAL_DATA = 0x26,      /* msg_cal_data: restore the calibration (e.g. after replacing the mainboard) */
    CMD_GET_CONFIG = 0x30,        /* cmd_get_config -> MSG_CONFIG */
    CMD_SET_CONFIG = 0x31,        /* cmd_set_config -> MSG_ACK, value is stored in EEPROM */
    CMD_CONFIG_DEFAULTS = 0x32,   /* all settings back to defaults; calibration data is kept */
    CMD_SET_CONFIG_FORCE = 0x33,  /* cmd_set_config: like SET_CONFIG, but bypass T max / T min may leave the original
                                   * limits (wider technical range); sets warning FAULT_BYPASS_OVERRIDE */
    CMD_GET_CONFIG_ALL = 0x34,    /* cmd_get_config_all -> MSG_CONFIG_ALL (all values from 'first' on, one frame) */
    CMD_GET_CONFIG_META = 0x35,   /* cmd_get_config -> MSG_CONFIG_META: default and limits of a value (installer page,
                                   * own addition 11.12.2026) */
    CMD_GET_TIME = 0x38,          /* -> MSG_TIME (from the RTC, if fitted) */
    CMD_SET_TIME = 0x39,          /* cmd_set_time: writes the RTC (e.g. after NTP sync on the XIAO) */
    CMD_GET_SCHEDULE = 0x3A,      /* cmd_schedule_index -> MSG_SCHEDULE (timer program) */
    CMD_SET_SCHEDULE = 0x3B,      /* program_entry */
    CMD_SPS30_CLEAN = 0x40,       /* cmd_port: start the SPS30 fan cleaning on that port */
    CMD_RESCAN_NODES = 0x41,      /* probe all sensor ports again -> MSG_NODE_PRESENCE */
    CMD_CO2_FRC = 0x42,           /* cmd_co2_frc: maintenance calibration of an SCD41 (fans at the chosen level, wait until the
                                   * value is stable, forced recalibration) -> MSG_CO2_EVENT when done */
    CMD_CO2_ABORT = 0x43,         /* abort a running CMD_CO2_FRC */
    CMD_CO2_RESET = 0x44,         /* forget the CO2 baseline history and the offset (e.g. after moving the unit) */
    CMD_CTRL_DISABLE = 0x45,      /* cmd_ctrl_disable: switch automatic functions (CTRL_F_*) off at runtime, in
                                   * addition to CFG_CTRL_FUNCS; cleared on link loss */
    CMD_SET_FLOW = 0x47,          /* cmd_request_flow: exact exhaust flow from the XIAO (Home Assistant control),
                                   * flow 0xFFFF = end; the protection functions stay, link loss ends it */
    CMD_DEMAND_CO2 = 0x48,        /* cmd_demand_co2: runtime CO2 target of the demand mode (not stored) */
    CMD_KINDLE = 0x49,            /* only with P300_KINDLE (below), else RES_UNKNOWN_CMD; */            /* cmd_ctrl_disable layout, byte 1 = start the kindling aid for CFG_KINDLE_MIN, 0 = stop:
                                   * extract fan off, supply at least level 2 (overpressure while lighting a fireplace;
                                   * own addition, user 13.12.2026) */
    CMD_GAS_STATE = 0x4A,         /* msg_gas_state: learned VOC baselines back after a restart of the AVR (below) */
    CMD_REQUEST_FLOW = 0x46,      /* cmd_request_flow: minimum exhaust flow from the XIAO (room sensors) */
    CMD_GATEWAY_TEST = 0x7D,      /* no payload -> MSG_ACK, then the XIAO link becomes Modbus RTU 4800 8N1, slave 1,
                                   * with the register model of the original mainboard (as on J9), so the gateway mode
                                   * of the XIAO can be tested on this board (user 11.12.2026). The AVR keeps
                                   * controlling the unit on its own; back only by a reset (the XIAO over UPDI, SW1,
                                   * power). */
    CMD_REBOOT = 0x7E,            /* cmd_reboot */
};

/* ---------------------------------------------------------------- messages (AVR -> XIAO) */
enum proto_msg {
    MSG_ACK = 0x80,
    MSG_INFO = 0x81,
    MSG_STATUS = 0x82,
    MSG_FANS = 0x83,
    MSG_TEMPS = 0x84,
    MSG_PRESSURE = 0x85,
    MSG_ANALOG = 0x86,
    MSG_NODE = 0x87,
    MSG_CONFIG = 0x88,
    MSG_NODE_PRESENCE = 0x89,
    MSG_EVENT = 0x8A,
    MSG_CALIBRATION = 0x8B,
    MSG_TIME = 0x8C,
    MSG_SCHEDULE = 0x8D,
    /* 0x8E was MSG_LEGACY (migration over J9 by the AVR, removed 14.11.2026): do not reuse */
    MSG_CAL_DATA = 0x8F,
    MSG_P300_REGS = 0x90,         /* msg_p300_regs: answer to CMD_P300_READ */
    MSG_CONFIG_ALL = 0x91,        /* msg_config_all: answer to CMD_GET_CONFIG_ALL */
    MSG_CO2 = 0x92,               /* msg_co2: with every new reading of the control sensor (every 5 s) */
    MSG_CO2_DAY = 0x93,           /* msg_co2_day: once a day (end of the day), for the history on the XIAO */
    MSG_CO2_EVENT = 0x94,         /* msg_co2_event: calibration events (FRC, sensor changed, reset) */
    MSG_DEMAND = 0x95,            /* msg_demand: every report period while the demand mode is on */
    MSG_CONFIG_META = 0x96,       /* msg_config_meta */
    MSG_GAS_STATE = 0x97,         /* msg_gas_state: learned VOC baselines of the SGP41, once a minute */
};

/* ACK result codes */
enum proto_result {
    RES_OK = 0,
    RES_BAD_LENGTH = 1,
    RES_BAD_VALUE = 2,
    RES_UNKNOWN_CMD = 3,
    RES_BUSY = 4,             /* e.g. calibration running */
    RES_NOT_POSSIBLE = 5,     /* preconditions not met (see MSG_EVENT for the reason) */
    RES_NO_HARDWARE = 6,      /* e.g. no pressure sensor, no RTC, no node on that port */
    RES_LOCKED = 7,           /* function owned by the firmware (e.g. K4 while the heater function is enabled) */
};

/* ---------------------------------------------------------------- shared enums */
enum op_state { /* MSG_STATUS.state */
    STATE_STARTUP = 0,        /* relays off, bypass homing may run */
    STATE_NORMAL = 1,
    STATE_OFF = 2,            /* level 0: fans stopped via 0 V (no mains relay for the fans) */
    STATE_FROST = 3,          /* frost protection cycle (supply fan throttled) */
    STATE_SUPPLY_COLD = 4,    /* supply air < limit: fans off for a while (original Error 08) */
    STATE_CALIBRATION = 5,
    STATE_FAN_FAULT = 6,      /* both fans stopped after a fan failure */
    STATE_MANUAL = 7,         /* CMD_FAN_MANUAL test mode */
    STATE_FROST_STOP = 8,     /* fireplace setting: off for 4 h instead of the frost cycle (original state 0x0A) */
};

/* Where the active level comes from (highest priority first after the safety functions): XIAO request, timer
 * program, level set by the remote control / user (at power-up: fallback level). */
enum level_source { LEVEL_SRC_REMOTE = 0, LEVEL_SRC_PROGRAM = 1, LEVEL_SRC_XIAO = 2,
                    /* 3-5 were CO2 by day, night mode, pre-ventilation (removed 11.12.2026), not used again */
                    LEVEL_SRC_XIAO_FLOW = 6, /* minimum flow of the XIAO (CMD_REQUEST_FLOW) */
                    LEVEL_SRC_DEMAND = 7,   /* demand mode: flow from the profile of the level */
                    LEVEL_SRC_J8 = 8        /* J8: contact pin 2 / 4 (level 1 / 3) or 0-10 V on pin 7 (flow) */ };
/* Automatic functions: CFG_CTRL_FUNCS (stored), CMD_CTRL_DISABLE (runtime, XIAO), MSG_STATUS.ctrl_active */
#define CTRL_F_BASELINE 0x01      /* software baseline correction of the CO2 value (the CO2 / night / pre-ventilation /
                                   * bedroom functions of 17.11.2026 are gone: demand mode, removed 11.12.2026) */
#define CTRL_F_ALL 0x01
/* MSG_STATUS.remote_flags */
#define REMOTE_SUMMER 0x01        /* summer mode: supply fan off */
#define REMOTE_SOS 0x02           /* SOS: extract fan off until restart */
#define REMOTE_STANDBY 0x04       /* level 0 standby, see standby_left_min */
#define REMOTE_1F_OFF 0x08        /* level 1F in its off phase */
#define REMOTE_KINDLE 0x10        /* kindling aid running (CMD_KINDLE): extract fan off */

enum bypass_state { BYPASS_UNKNOWN = 0, BYPASS_CLOSED = 1, BYPASS_OPEN = 2, BYPASS_CLOSING = 3, BYPASS_OPENING = 4 };
/* Manual bypass modes. OPEN keeps the original protection: only while the outdoor air T1 is above T min (draughts,
 * condensation); below it the mode falls back to AUTO (EV_BYPASS_MODE_RESET), like the original summer mode below
 * 14 degC. OPEN_FORCED opens regardless of T min and sets the warning FAULT_BYPASS_OVERRIDE. The bypass always
 * closes during a calibration and runs into the closed end stop after power-up. */
enum bypass_mode { BYPASS_MODE_AUTO = 0, BYPASS_MODE_OPEN = 1, BYPASS_MODE_CLOSED = 2, BYPASS_MODE_OPEN_FORCED = 3 };

enum cal_status { CAL_NONE = 0, CAL_OK = 1, CAL_FAILED = 2 };
enum cal_kind { CAL_KIND_REGULAR = 0, CAL_KIND_INITIAL = 1 };
enum cal_result {
    CAL_RES_RUNNING = 0,
    CAL_RES_OK = 1,
    CAL_RES_UNREACHABLE = 2,  /* pressure not reachable within the output limit (original Error 02) */
    CAL_RES_ICING = 3,        /* pressure reached below the minimum speed (original Error 07) */
    CAL_RES_ABORTED = 4,
    CAL_RES_TIMEOUT = 5,
    CAL_RES_PRECONDITION = 6, /* T4 < 2 degC, T1 < 0 degC, fault active, ... */
    CAL_RES_NO_SENSOR = 7,
};

enum pressure_source { PSRC_NONE = 0, PSRC_SDP810 = 1, PSRC_J7 = 2 };

/* Outputs for CMD_SET_OUTPUT */
enum output_id { OUT_EXT1 = 0, OUT_EXT2 = 1, OUT_K4 = 2 };

/* J15 pin 1 modes for CMD_SET_IO */
enum io_mode { IO_INPUT = 0, IO_INPUT_PULLUP = 1, IO_ANALOG = 2, IO_OUTPUT_LOW = 3, IO_OUTPUT_HIGH = 4 };

/*
 * Faults: bit n in MSG_STATUS.faults = fault code n. The code is also the blink code on the fault LED
 * (n short flashes, pause) and the beep code of the buzzer. Numbers 1-8 follow the original error numbers.
 */
enum fault_code {
    FAULT_UNCALIBRATED = 1,     /* warning: no valid calibration, fans run on fallback speeds */
    FAULT_PRESSURE_UNREACHABLE = 2,
    FAULT_TEMP_SENSOR = 3,      /* one of T1-T4 open or shorted */
    FAULT_PRESSURE_SENSOR = 4,  /* configured / detected pressure source lost */
    FAULT_FAN = 5,              /* fan does not turn although driven */
    FAULT_FILTER = 6,           /* warning: speed at calibration exceeds the filter reference by the limit */
    FAULT_ICING = 7,            /* calibration: pressure reached at too low speed */
    FAULT_SUPPLY_COLD = 8,      /* supply air below limit, fans stopped for a while */
    FAULT_LINK = 9,             /* XIAO was connected but sent nothing for link_timeout_s; its request expired */
    FAULT_I2C = 10,             /* an I2C bus is stuck (recovery attempted) */
    FAULT_CONFIG = 11,          /* EEPROM content invalid, defaults loaded */
    FAULT_RTC = 12,             /* warning: RTC fitted but time invalid (lost power) -> no schedule, no weekly calibration */
    FAULT_BYPASS_OVERRIDE = 13, /* warning: bypass forced open or T max / T min outside the original limits */
    FAULT_BYPASS_IMPLAUSIBLE = 14, /* warning: heat recovery / supply pressure do not fit the bypass position */
    FAULT_COUNT
};
#define FAULT_BIT(code) (1UL << (code))
/* Faults that only warn: no beep */
#define FAULT_WARNINGS (FAULT_BIT(FAULT_UNCALIBRATED) | FAULT_BIT(FAULT_FILTER) | FAULT_BIT(FAULT_LINK) | \
                        FAULT_BIT(FAULT_CONFIG) | FAULT_BIT(FAULT_RTC) | FAULT_BIT(FAULT_BYPASS_OVERRIDE) | \
                        FAULT_BIT(FAULT_BYPASS_IMPLAUSIBLE))

/* MSG_EVENT codes */
enum event_code {
    EV_BOOT = 1,              /* arg = reset flags (RSTCTRL.RSTFR) */
    EV_FAULT_SET = 2,         /* arg = fault code */
    EV_FAULT_CLEARED = 3,     /* arg = fault code */
    EV_BYPASS_DONE = 4,       /* arg = bypass_state reached */
    EV_REQUEST_EXPIRED = 5,   /* arg = level the AVR runs now (XIAO request ended or link lost) */
    EV_FROST_START = 6,
    EV_FROST_END = 7,
    EV_CONFIG_CHANGED = 8,    /* arg = config id */
    EV_NODE_CHANGED = 9,      /* arg = port */
    EV_I2C_RECOVERY = 10,     /* arg = bus (1 = TWI1; TWI0 is not connected) */
    EV_CAL_SCHEDULED = 11,    /* weekly calibration started by the AVR itself (RTC) */
    EV_FACTORY_RESET = 12,    /* SW1 held at power-up: arg 1 = settings + schedule, 2 = also calibration */
    /* 13 was EV_MIGRATION (removed 14.11.2026): do not reuse */
    EV_BYPASS_MODE_RESET = 14, /* manual BYPASS_MODE_OPEN ended because T1 fell below T min; arg = T1 in 0.1 degC */
    EV_BUTTON_LONG = 15,      /* SW1 held >= 10 s at runtime: the XIAO resets its Wi-Fi and login settings */
    EV_STORE_BEGIN = 16,      /* settings go to the flash in STORE_PAUSE_MS: the XIAO sends nothing until EV_STORE_END
                               * (at most STORE_HOLD_MS); bytes arriving while the flash is busy are lost */
    EV_STORE_END = 17,        /* arg = 0 written, 1 write/verify error, 2 not writable (fuses, INFO_STORE_FUSES) */
    EV_MANUAL_CLOSED = 18,    /* fan test (CMD_FAN_MANUAL) ended: pressure built up, the housing is closed; arg = |dp| mPa */
    EV_PROGRAM_RESUMED = 19,  /* after power-up a timer program that should run now was started; arg = program 0-19 */
};
/* Settings and timer programs in the AVR flash (firmware/avr/src/settings.c): two pages at the end of the flash,
 * written in turn, the valid one with the higher sequence number counts. The AVR can only write them with the fuses
 * BOOTSIZE = STORE_FUSE_BOOTSIZE (firmware in the BOOT section, 0x00000-0x1FBFF) and CODESIZE = STORE_FUSE_CODESIZE
 * (rest = APPCODE: the two pages); the XIAO sets the fuses over UPDI after flashing (lib/updi.c). */
#define STORE_FUSE_BOOTSIZE 0xFE /* x 512 bytes */
#define STORE_FUSE_CODESIZE 0x00
#define STORE_PAGE_A 0x1FC00UL
#define STORE_PAGE_B 0x1FE00UL
#define STORE_PAUSE_MS 20u
#define STORE_HOLD_MS 300u

/* p300_import.bits: what was found valid in the data of an original mainboard (lib/p300_import.h) */
#define MIGR_FOUND 0x01           /* original mainboard answered */
#define MIGR_RADIO 0x02           /* radio address (Reg 5/6) -> CFG_RADIO_ADDR */
#define MIGR_SETTINGS 0x04        /* base flow, variant, bypass temperatures */
#define MIGR_HOURS 0x08           /* operating hours (16 bit, see CMD_SET_HOURS for the wrap correction) */
#define MIGR_SERVICE 0x10         /* service countdown */
#define MIGR_REFERENCE 0x20       /* fan reference speeds (Reg 43/44) */
#define MIGR_SCHEDULE 0x40        /* timer programs (only if no own program was set) */

/* Sensor node kinds (MSG_NODE.kind, MSG_NODE_PRESENCE bit = 1 << (kind - 1)) */
enum node_kind { NODE_SHT45 = 1, NODE_SCD41 = 2, NODE_SGP41 = 3, NODE_SPS30 = 4 };
#define NODE_PORTS 5 /* J30-J34 = port 0-4 = TCA9548A channel 7, 4, 6, 5, 3 */

/* Configuration ids (CMD_GET_CONFIG / CMD_SET_CONFIG). Values are int32. Defaults and limits: settings.c */
enum config_id {
    CFG_VARIANT = 0,            /* 0 = AP300 (reference flows 200/160 m3/h), 1 = AP450 (300/230 m3/h) */
    CFG_BASE_FLOW = 1,          /* m3/h at level 2 (exhaust) */
    CFG_LEVEL1_PCT = 2,
    CFG_LEVEL3_PCT = 3,
    CFG_SUPPLY_RATIO_PCT = 4,   /* supply flow in % of exhaust flow */
    CFG_FALLBACK_LEVEL = 5,     /* level after power-up (until the remote control, a program or the XIAO sets one) */
    CFG_LINK_TIMEOUT_S = 6,     /* XIAO silent this long -> its request expires; 0 = keep the request */
    CFG_BYPASS_ENABLED = 7,
    CFG_BYPASS_TMAX = 8,        /* 0.1 degC: extract air (T3) must be above */
    CFG_BYPASS_TMIN = 9,        /* 0.1 degC: outdoor air (T1) must be above */
    CFG_BYPASS_RUNTIME_S = 10,  /* motor run time per move */
    CFG_FROST_ON = 11,          /* 0.1 degC: T4 below -> frost cycle */
    CFG_FROST_OFF = 12,         /* 0.1 degC: T4 above -> end of frost cycle */
    CFG_FROST_DELAY_S = 13,
    CFG_FROST_SUPPLY_MIN_RPM = 14,
    CFG_FROST_EXHAUST_MIN_RPM = 15,
    CFG_SUPPLY_COLD = 16,       /* 0.1 degC: T2 below -> fans off */
    CFG_SUPPLY_COLD_OFF_MIN = 17,
    CFG_HEATER_ENABLED = 18,
    CFG_HEATER_T1_ON = 19,      /* 0.1 degC */
    CFG_HEATER_T4_TARGET = 20,  /* unused since 13.12.2026 (the original regulates on T2: CFG_HEATER_T2_TARGET) */
    CFG_HEATER_MIN_SUPPLY_RPM = 21,
    CFG_FALLBACK_RPM_EXHAUST = 22, /* rpm at level 2 without calibration */
    CFG_FALLBACK_RPM_SUPPLY = 23,
    CFG_FAN_FF_GAIN = 24,       /* PWM steps per 1000 rpm (feed forward) */
    CFG_FAN_KP = 25,            /* PWM steps per 1000 rpm error */
    CFG_FAN_KI = 26,            /* PWM steps per 1000 rpm error and second */
    CFG_FAN_MIN_OUTPUT = 27,    /* 0-255: lowest PWM duty of a running fan (the fan needs 10 %) */
    CFG_FAN_MAX_RPM = 28,
    CFG_FILTER_WARN_PCT = 29,
    CFG_BUZZER_ENABLED = 30,
    CFG_BUZZER_REPEAT_MIN = 31, /* repeat beep code of active faults, 0 = once */
    CFG_PRESSURE_SOURCE = 32,   /* 0 = auto (SDP810 before J7), 1 = SDP810, 2 = J7, 3 = none */
    CFG_CAL_DP_HIGH = 33,       /* 0.1 Pa */
    CFG_CAL_DP_LOW = 34,        /* 0.1 Pa */
    CFG_SDP_INVERT = 35,        /* bit 0 exhaust, bit 1 supply: invert sign of the SDP810 reading */
    CFG_REPORT_PERIOD_MS = 36,
    CFG_WEEKLY_CAL = 37,        /* 1 = weekly calibration by the AVR (RTC) */
    CFG_WEEKLY_CAL_DAY = 38,    /* 0 = Sunday ... 6 = Saturday; original: Monday 10:00 */
    CFG_WEEKLY_CAL_HOUR = 39,
    CFG_SCHEDULE_ENABLED = 40,  /* timer programs active */
    CFG_RADIO_ADDR = 41,        /* address reported to the remote control's radio module (original Reg 5/6, high
                                 * byte = Reg 5); 0xFAFA = unknown (value of an original board without address) */
    CFG_FIREPLACE = 42,         /* Reg 13: 0 none, 1 fireplace (set on the remote control), 4 factory value */
    CFG_STANDBY_H = 43,         /* Reg 42: standby duration after switching off, hours (remote control writes 2) */
    CFG_CTRL_FUNCS = 44,        /* CTRL_F_* enabled (the XIAO can switch each off also at runtime) */
    CFG_CO2_OUTDOOR = 45,       /* ppm: assumed outdoor level (baseline target and demand calculation) */
    CFG_CO2_PORT = 46,          /* port of the control sensor, -1 = first port with an SCD41 */
    CFG_STARTUP_DELAY_S = 47,   /* s: fans stay off after power-up (time to close the housing), 2 short beeps at start */
    /* sensor boards (10.12.2026): bits 0-14 place of port J30..J34, 3 bits each (SMAP_LOC_*); bits 16-19: measuring
     * point T1..T4 shown from the SHT45 at its place instead of the NTC (web UI, home automation, heat recovery,
     * remote control). Bypass and frost protection always use the NTC; only a failed NTC is replaced by that SHT45. */
    CFG_SENSOR_MAP = 48,
    /* remote control display (10.12.2026): 5 bits per field T1, T2, T3, T4, S1, S2 (bits 0-4, 5-9, ...), RVIEW_* */
    CFG_REMOTE_VIEW = 49,
    /* demand mode (10.12.2026): instead of the fixed flow of the level, level 1 night / 2 normal / 3 airing each run a
     * profile; 1F, off and the original rules stay. The switch is kept in the EEPROM (changed often, e.g. by Home
     * Assistant), the profiles in the flash. Replaces the day/night CO2 functions of 17.11.2026 (removed 11.12.2026). */
    CFG_DEMAND = 50,            /* 0 fixed flows, 1 demand */
    CFG_PROFILE = 51,           /* 51 + 7 x (level - 1) + PROF_*: profile of level 1-3 (up to 71) */
    CFG_BYPASS_DEW = 72,        /* 1 = with SHT45 at outdoor (T1) and extract air (T3): open only if the outdoor dew
                                 * point is not above the indoor one + CFG_BYPASS_DEW_MARGIN */
    CFG_BYPASS_DEW_MARGIN = 73, /* 0.1 K */
    CFG_BYPASS_GOAL = 74,       /* 0 cool (original: open when the extract air is above T max and the outdoor air
                                 * cooler), 1 warm (open when the outdoor air is warmer and the extract air below
                                 * T max, e.g. a warm spring day) */

    CFG_HX_TYPE = 75,           /* heat exchanger: 0 sensible (original, plastic plates), 1 enthalpy (membrane, moves
                                 * water vapour too). Decides whether the bypass changes the humidity let in. */

    CFG_DEMAND_PA_MAX = 76,     /* 0.1 Pa, 0 = off: demand mode on level 1/2 stays below this pressure drop across the
                                 * exchanger on both sides (user 10.12.2026; 50 Pa = upper calibration point, above it the
                                 * flow is extrapolated); level 3, Home Assistant flow and J8 0-10 V pass it (26.12.2026) */
    CFG_DEMAND_CURVE = 77,      /* demand control curve (user 10.12.2026): 0 tolerant, 1 quiet, 2 balanced, 3 fast,
                                 * 4 strict (demand.c CURVES) */
    /* J8 inputs (user 12.12.2026), J8_MODE_*: pin 2 (air quality) and pin 4 (humidity). Pin 7 needs no setting: below
     * 1.5 V it requests nothing, as on the original without an external level. */
    CFG_J8_AQ_MODE = 78,        /* pin 2: J8_MODE_CONTACT = level 1 as the original, J8_MODE_SENSOR = CO2 0-10 V */
    CFG_J8_RH_MODE = 79,        /* pin 4: J8_MODE_CONTACT = level 3 as the original, J8_MODE_SENSOR = humidity 0-10 V */
    CFG_J8_AQ_FULL = 80,        /* ppm at 10 V on pin 2 (sensor mode), 0 V = 0 ppm */
    CFG_J8_RH_FULL = 81,        /* % at 10 V on pin 4 (sensor mode), 0 V = 0 % */
    CFG_HEATER_T2_TARGET = 82,  /* 0.1 degC: pre-heater steps up below, down above (original 16 degC, XDATA 0x0171) */
    CFG_KINDLE_MIN = 83,        /* minutes of the kindling aid (CMD_KINDLE) */
    /* smoke protection in demand mode (user 19.12.2026): outdoor VOC index (SGP41 at T1) at or above CFG_SMOKE_VOC
     * for 10 min (passing cars stay below 6 min) -> the flow goes to the profile minimum; humidity, VOC and NOx no
     * longer raise it, CO2 only above its target + CFG_SMOKE_CO2. Released after 20 min below 3/5 of the threshold. */
    CFG_SMOKE_VOC = 84,         /* VOC index, 0 = off */
    CFG_SMOKE_CO2 = 85,         /* ppm added to the CO2 target meanwhile */
    CFG_COUNT
};
enum { J8_MODE_OFF = 0, J8_MODE_CONTACT = 1, J8_MODE_SENSOR = 2 };
/* CFG_SENSOR_MAP places: the four air paths of the unit, numbered like T1-T4 */
enum { SMAP_LOC_NONE = 0, SMAP_LOC_OUTDOOR = 1, SMAP_LOC_SUPPLY = 2, SMAP_LOC_EXTRACT = 3, SMAP_LOC_EXHAUST = 4 };
#define SMAP_LOC(map, port) ((uint8_t)(((uint32_t)(map) >> (3u * (port))) & 7u))
#define SMAP_SHT_BIT(i) (1ul << (16u + (i))) /* measuring point T(i+1) from the SHT45 */
#define SMAP_DEFAULT (1l | 2l << 3 | 3l << 6 | 4l << 9) /* J30 outdoor, J31 supply, J32 extract, J33 exhaust */
/* CFG_REMOTE_VIEW codes per field; a T field shows whole units (int8), an S field the value / 2 (the remote control
 * shows the register x 2, so 0-510 in steps of 2) */
enum {
    RVIEW_DEFAULT = 0,  /* as the original: T1-T4 = measuring point T1-T4, S1/S2 = exhaust / supply flow */
    RVIEW_POINT_T = 1,  /* 1-4: temperature of measuring point T1-T4 (source as CFG_SENSOR_MAP) */
    RVIEW_RH = 5,       /* 5-8: humidity at place 1-4 (SHT45) */
    RVIEW_NTC = 9,      /* 9-12: NTC T1-T4 */
    RVIEW_SHT_T = 13,   /* 13-16: SHT45 temperature at place 1-4 */
    RVIEW_FLOW_EXHAUST = 17,
    RVIEW_FLOW_SUPPLY = 18,
    RVIEW_RPM_EXHAUST = 19, /* 19/20: fan speed / 10 (the remote shows 182 for 1820 rpm) */
    RVIEW_RPM_SUPPLY = 20,
    RVIEW_HR_SUPPLY = 21,   /* 21/22: heat recovery % supply side (T2 - T1) / (T3 - T1), extract side (T3 - T4) / (T3 - T1) */
    RVIEW_HR_EXTRACT = 22,
    RVIEW_PA_EXHAUST = 23,  /* 23/24: pressure of the control source, Pa (amount) */
    RVIEW_PA_SUPPLY = 24,
    RVIEW_CO2 = 25,         /* CO2 of the control sensor (corrected) / 10 (the remote shows 046 for 460 ppm) */
    RVIEW_COUNT = 26
};
/* profile values (CFG_PROFILE + 7 x (level - 1) + PROF_*), 0 = off / default */
enum {
    PROF_FLOW_MIN = 0,          /* m3/h exhaust, 0 = flow of level 1 */
    PROF_FLOW_MAX = 1,          /* m3/h exhaust, 0 = level 1: flow of level 2, otherwise flow of level 3 */
    PROF_CO2 = 2,               /* ppm target of the control sensor, 0 = off */
    PROF_RH_MAX = 3,            /* %RH of the extract air (SHT45 at place 3): above it the flow rises, 0 = off */
    PROF_RH_MIN = 4,            /* %RH of the extract air: below it the flow is held down (dry winter air; CO2 still
                                 * raises it), 0 = off */
    PROF_VOC = 5,               /* VOC index target (SGP41 at place 3, 100 = average), 0 = off */
    PROF_NOX = 6,               /* NOx index target (1 = clean), 0 = off */
    PROF_COUNT = 7
};
#define CFG_PROF(level, v) ((uint8_t)(CFG_PROFILE + PROF_COUNT * ((level) - 1u) + (v)))
#define RVIEW_FIELD(view, f) ((uint8_t)(((uint32_t)(view) >> (5u * (f))) & 31u))

/* ---------------------------------------------------------------- payloads */
typedef struct PROTO_PACKED {
    uint8_t level;              /* 0-3 */
    uint16_t duration_min;      /* 0 = until CMD_CLEAR_LEVEL (still ends on link loss if link_timeout_s > 0) */
} cmd_set_level;
typedef struct PROTO_PACKED { uint8_t mode; } cmd_set_bypass_mode;         /* bypass_mode */
typedef struct PROTO_PACKED { uint8_t output; uint8_t on; } cmd_set_output;
typedef struct PROTO_PACKED { uint8_t mode; } cmd_set_io;                  /* io_mode */
typedef struct PROTO_PACKED { uint8_t count; uint16_t on_ms; uint16_t off_ms; } cmd_buzzer;
typedef struct PROTO_PACKED { uint8_t enable; uint8_t out_exhaust; uint8_t out_supply; } cmd_fan_manual;
typedef struct PROTO_PACKED { uint8_t kind; } cmd_start_calibration;       /* cal_kind */
typedef struct PROTO_PACKED { uint8_t id; } cmd_get_config;
typedef struct PROTO_PACKED { uint8_t id; int32_t value; } cmd_set_config;
/* Local time (the RTC runs on local time like the original mainboard; the XIAO re-sends it after DST changes) */
typedef struct PROTO_PACKED { uint32_t local_time; } cmd_set_time;         /* seconds since 1970-01-01 00:00 local */
/* Timer programs as on the original mainboard (Reg 512 ff., 20 x 6 bytes): on the days in 'days' (Monday = bit 0 ...
 * Sunday = bit 6) the level becomes 'level' at the start time and returns to the level before at the end time.
 * days 0 = program unused. */
#define SCHEDULE_ENTRIES 20
typedef struct PROTO_PACKED { uint8_t index; } cmd_schedule_index;
typedef struct PROTO_PACKED {
    uint8_t index;
    uint8_t level, days, start_h, start_m, end_h, end_m; /* same order as the original bytes */
} program_entry;
/* P300 register model (byte addresses of the original, p300_regs.h); n <= 120 */
typedef struct PROTO_PACKED { uint16_t addr; uint8_t n; uint8_t vals[120]; } cmd_p300_write; /* len 3 + n */
typedef struct PROTO_PACKED { uint16_t addr; uint8_t n; } cmd_p300_read;
typedef struct PROTO_PACKED { uint16_t addr; uint8_t n; uint8_t vals[120]; } msg_p300_regs;   /* len 3 + n */
typedef struct PROTO_PACKED { uint8_t port; } cmd_port;
typedef struct PROTO_PACKED { uint8_t magic; } cmd_reboot;                 /* must be 0x5A */
/* port 0xFF = control sensor; ref_ppm 0 = CFG_CO2_OUTDOOR (module plugged into the supply air / outdoor air) */
typedef struct PROTO_PACKED { uint8_t port; uint16_t ref_ppm; } cmd_co2_frc;
typedef struct PROTO_PACKED { uint8_t mask; } cmd_ctrl_disable;          /* CTRL_F_* off at runtime, 0 = none */
/* minimum exhaust flow (m3/h, 0 = clear) for duration_min (0 = until cleared; ends on link loss). Raises the flow
 * of the level like the CO2 demand; at night limited to the night maximum. */
typedef struct PROTO_PACKED { uint16_t flow; uint16_t duration_min; } cmd_request_flow;
/* ppm 400-2000, 0 = CO2 control off, 0xFFFF = target of the profile again; ends on link loss */
typedef struct PROTO_PACKED { uint16_t ppm; } cmd_demand_co2;
/* Operating hours: written as is (also lower values). service_left_h: 0xFFFF = keep the service countdown */
typedef struct PROTO_PACKED { uint32_t hours; uint16_t service_left_h; } cmd_set_hours;
/* Calibration data (CMD_SET_CAL_DATA / MSG_CAL_DATA) */
typedef struct PROTO_PACKED {
    uint8_t status;             /* cal_status */
    uint8_t point;              /* 0 = high point, 1 = low point */
    uint16_t rpm_exhaust, rpm_supply;   /* speeds that produced the target pressure */
    uint16_t ref_exhaust, ref_supply;   /* filter reference */
    uint16_t count;             /* successful calibrations */
    uint32_t service_start_h;   /* operating hours at the start of the service countdown */
} msg_cal_data;

typedef struct PROTO_PACKED { uint8_t ref_seq; uint8_t ref_type; uint8_t result; } msg_ack;

#define HW_J7_PRESENT 0x01      /* old analog pressure board answers on J7 */
#define HW_SDP_EXHAUST 0x02     /* SDP810 exhaust (TCA9548A channel 7, with port 0) */
#define HW_SDP_SUPPLY 0x04      /* SDP810 supply (TCA9548A channel 6, with port 2) */
#define HW_TCA 0x08             /* TCA9548A answers */
#define HW_RTC 0x10             /* RTC answers */
typedef struct PROTO_PACKED {
    uint8_t proto_version;
    uint8_t fw_major, fw_minor, fw_patch;
    uint8_t reset_flags;        /* RSTCTRL.RSTFR at boot */
    uint8_t hw_flags;           /* HW_* */
    uint32_t uptime_s;
    uint16_t uart_errors;
    uint32_t fw_build;          /* git commit of the build (first 8 hex digits), 0 = unknown */
    uint8_t fw_dirty;           /* 1 = built from a working tree with uncommitted changes */
    uint16_t fw_crc;            /* CRC-16/CCITT-FALSE over the application flash (0 .. end of .text/.data image) */
    uint32_t operating_h;       /* operating hours (powered), wear-levelled in EEPROM */
    uint16_t service_left_h;    /* service countdown like the original Reg 40/41, 0 = due; 9000 while not calibrated */
    uint8_t state_flags;        /* INFO_* */
} msg_info;
#define INFO_DEFAULTS 0x01      /* settings were invalid at power-up and set to defaults (new / erased AVR):
                                 * the XIAO may restore its backup */
/* 0x02 was INFO_MIGRATED (removed 14.11.2026) */
#define INFO_STORE_FUSES 0x04   /* fuses BOOTSIZE/CODESIZE not set: settings cannot be stored in the flash (they hold
                                 * until the next power-up); the XIAO sets the fuses over UPDI */

typedef struct PROTO_PACKED {
    uint8_t state;              /* op_state */
    uint8_t level;              /* 0-3, active level (before safety functions) */
    uint8_t level_source;       /* level_source */
    uint16_t request_left_min;  /* remaining minutes of the XIAO request, 0xFFFF = unlimited, 0 = none */
    uint32_t faults;            /* FAULT_BIT(n) */
    uint8_t bypass_state;
    uint8_t bypass_mode;
    uint8_t drivers;            /* bit 0 K1 alarm, 1 K2, 2 K3, 3 K4, 4 EXT1, 5 EXT2, 6 buzzer */
    uint8_t cal_status;         /* cal_status */
    uint8_t cal_point;          /* 0 = high point, 1 = low point */
    int16_t filter_pct10;       /* speed increase vs. filter reference in 0.1 %, PROTO_INVALID_I16 if unknown */
    uint8_t pressure_source;    /* pressure_source in use */
    uint8_t heater_active;
    uint16_t heater_mv;         /* 0-10 V output (J8 pin 5) in mV */
    uint8_t p300_level;         /* Reg 0 as the remote control sees it: 0-3, 9 = 1F */
    int8_t program;             /* running timer program 0-19, -1 = none */
    uint8_t remote_flags;       /* REMOTE_* */
    uint16_t standby_left_min;
    uint16_t settings_crc;      /* CRC over all configuration values and timer programs (not calibration, hours or
                                 * measurements): changes whenever a setting changes, also from the remote control.
                                 * The XIAO makes a new backup version when it changes. */
    uint8_t ctrl_active;        /* CTRL_F_* acting now */
    uint8_t ctrl_disabled;      /* runtime mask of CMD_CTRL_DISABLE */
    uint8_t ctrl_funcs;         /* CFG_CTRL_FUNCS (stored switches) */
    uint16_t auto_flow;         /* exhaust flow set by the automatic functions, m3/h, 0 = none (flow of the level) */
    uint16_t xiao_flow_left_min; /* CMD_REQUEST_FLOW: remaining minutes, 0 = none, 0xFFFF = unlimited */
} msg_status;

typedef struct PROTO_PACKED {
    uint16_t flow_exhaust, flow_supply;     /* setpoints m3/h */
    uint16_t rpm_set_exhaust, rpm_exhaust;  /* setpoint and measured */
    uint16_t rpm_set_supply, rpm_supply;
    uint8_t out_exhaust, out_supply;        /* 0-255 = 0-10 V */
} msg_fans;

typedef struct PROTO_PACKED { int16_t t[4]; } msg_temps; /* T1 outdoor, T2 supply, T3 extract, T4 exhaust (0.01 degC) */

typedef struct PROTO_PACKED {
    uint8_t source;             /* pressure_source used for control */
    int32_t sdp_exhaust, sdp_supply; /* mPa, PROTO_INVALID_I32 if missing */
    int32_t j7_exhaust, j7_supply;   /* mPa from J7 (sensor 1 / 2) */
    uint16_t j7_zero_1_mv, j7_zero_2_mv; /* zero point of the J7 board (voltage at 0 Pa), 1000 until measured */
    uint8_t j7_zero_valid;           /* bit 0 sensor 1, bit 1 sensor 2: zero measured at standstill since power-up */
} msg_pressure;                      /* version 7 ended after j7_supply: accept the shorter frame */

typedef struct PROTO_PACKED {
    uint16_t j8_aq_mv, j8_rh_mv, j8_vol_mv; /* J8 pin 2 / 4 / 7, input voltage (0-10 V) */
    uint16_t j7_1_mv, j7_2_mv;              /* J7 pin 2 / 3, input voltage (1-5 V) */
    uint8_t io_mode;
    uint16_t io_value;                      /* mV in analog mode, 0/1 otherwise */
    int16_t mcu_c10;                        /* AVR die temperature, 0.1 degC (PROTO_INVALID_I16: not yet), 10.12.2026 */
    uint16_t ram_free;                      /* bytes of RAM the stack never reached since the start */
} msg_analog;

/* MSG_NODE: header + kind specific data */
typedef struct PROTO_PACKED { uint8_t port; uint8_t kind; } msg_node_hdr;
typedef struct PROTO_PACKED { int16_t t; uint16_t rh; } node_sht45;                 /* 0.01 degC, 0.01 %RH */
typedef struct PROTO_PACKED { uint16_t co2; int16_t t; uint16_t rh; } node_scd41;   /* ppm, 0.01 degC, 0.01 %RH */
/* raw ticks; voc_index / nox_index: gas index of Sensirion (VOC 1-500, 100 = average of the last 24 h; NOx 1-500, 1 =
 * normal), 0 = not yet (first 45 s, NOx during conditioning). Index added 10.12.2026 (older AVR: 5 bytes). */
typedef struct PROTO_PACKED { uint16_t sraw_voc; uint16_t sraw_nox; uint8_t conditioning; uint16_t voc_index, nox_index; } node_sgp41;
typedef struct PROTO_PACKED {
    uint16_t mc_pm1, mc_pm25, mc_pm4, mc_pm10;      /* 0.1 ug/m3 */
    uint16_t nc_pm05, nc_pm1, nc_pm25, nc_pm4, nc_pm10; /* 0.1 #/cm3 */
    uint16_t typical_size;                          /* 0.001 um */
} node_sps30;

typedef struct PROTO_PACKED { uint8_t id; int32_t value; } msg_config;
/* default and limits of a configuration value; fmin/fmax: wider limits of CMD_SET_CONFIG_FORCE (= min/max if none) */
typedef struct PROTO_PACKED { uint8_t id; int32_t def, min, max, fmin, fmax; } msg_config_meta;
/* All configuration values in one frame. If count < total - first, request the rest with first = first + count. */
#define CONFIG_ALL_MAX 48
typedef struct PROTO_PACKED { uint8_t first; } cmd_get_config_all;
typedef struct PROTO_PACKED {
    uint8_t first, count, total; /* total = CFG_COUNT of this firmware */
    uint16_t settings_crc;       /* as msg_status.settings_crc */
    int32_t value[CONFIG_ALL_MAX];
} msg_config_all;                /* len 5 + 4 x count */
typedef struct PROTO_PACKED { uint8_t kinds[NODE_PORTS]; } msg_node_presence;   /* bit (kind - 1) */
typedef struct PROTO_PACKED { uint8_t code; int32_t arg; } msg_event;
typedef struct PROTO_PACKED {
    uint8_t kind, result, point, step; /* step: 0 idle, 1 bypass, 2 pre-run, 3 rest (fans off, J7 zero), 4 start speed, 5 regulate */
    uint16_t rpm_exhaust, rpm_supply;
    uint8_t out_exhaust, out_supply;
    int32_t dp_exhaust, dp_supply;          /* mPa */
    int32_t dp_target;                      /* mPa */
} msg_calibration;
typedef struct PROTO_PACKED { uint32_t local_time; uint8_t valid; } msg_time; /* valid = 0: no RTC or time lost */

/* CO2 (control sensor = CFG_CO2_PORT or the first port with an SCD41) */
#define CO2_FLAG_CORRECTED 0x01  /* ppm contains the baseline offset (CFG_CO2_BASELINE and enough days) */
#define CO2_FLAG_ASC_OFF 0x02    /* automatic self-calibration of the sensor switched off (done at every start) */
#define CO2_FLAG_FRC 0x04        /* maintenance calibration running */
#define CO2_FLAG_FRC_PENDING 0x08 /* FRC done before enough days: the next baseline becomes the reference */
enum co2_frc_phase { CO2_FRC_IDLE = 0, CO2_FRC_WAIT = 1, CO2_FRC_RUN = 2 };
typedef struct PROTO_PACKED {
    uint8_t port;
    uint8_t flags;              /* CO2_FLAG_* */
    uint16_t raw_ppm;           /* as read from the sensor */
    uint16_t ppm;               /* corrected value (used for control) */
    int16_t offset;             /* ppm = raw_ppm + offset (if CO2_FLAG_CORRECTED) */
    uint16_t baseline;          /* estimated outdoor level in raw ppm, 0xFFFF = not yet (fewer than 3 days) */
    uint8_t baseline_src;       /* lib/co2_baseline.h co2_bl_source */
    uint8_t days;               /* stored days (0-14) */
    uint16_t source_dlh;        /* estimated CO2 source of the home, 0.1 l/h (about 15-20 l/h per person), 0xFFFF =
                                 * not yet */
    uint8_t frc_phase;          /* co2_frc_phase */
    uint16_t frc_left_s;        /* CO2_FRC_WAIT: seconds until the timeout */
    uint8_t serial[6];          /* SCD41 serial number, big endian */
} msg_co2;

/* demand mode: state of the controller (demand.c). Each demand is 0-100 % of the range flow min - max of the profile;
 * the highest one sets the flow; dry air (PROF_RH_MIN) limits all but CO2. 0xFF = off or no sensor value. */
#define DEMAND_F_ACTIVE 0x01     /* demand mode on and a profile runs (level 1-3, not 1F, no calibration) */
#define DEMAND_F_CO2_HOLD 0x02   /* CO2 ignored: fans stopped or just started (still air in the duct) */
#define DEMAND_F_RH_WET 0x04     /* outdoor air wetter (dew point T1 > T3): more air wets, too dry raises the flow,
                                  * too humid holds it down */
#define DEMAND_F_RH_NONE 0x08    /* dew points about equal: air exchange does not change the humidity, left out */
#define DEMAND_F_PA_LIMIT 0x20   /* the flow is held below CFG_DEMAND_PA_MAX */
#define DEMAND_F_OUT_BAD 0x10    /* VOC / NOx index outdoors (SGP41 at T1) raised: VOC / NOx do not raise the flow */
#define DEMAND_F_SMOKE 0x40      /* smoke protection (CFG_SMOKE_VOC): flow at the profile minimum, CO2 tolerates more */
/* VOC baselines (user 19.12.2026): after a restart (firmware update, watchdog) every SGP41 would learn its baseline
 * anew, the VOC index means little for about an hour. The AVR reports the states of the Sensirion algorithm
 * (GasIndexAlgorithm_get_states: mean and std of the raw signal) once a minute, the XIAO keeps the last report in RAM
 * that survives its own restart and gives it back with CMD_GAS_STATE after the AVR restarted. Sensirion: states only
 * after 3 h of operation, and only to resume after an interruption of up to 10 min; NOx has none (learns anew).
 * The AVR takes a state only for an SGP41 that started less than 5 min ago. Floats little endian (IEEE 754). */
typedef struct PROTO_PACKED {
    uint8_t valid;              /* bit per port: state present (SGP41 running for at least 3 h) */
    float mean[NODE_PORTS];     /* state0 */
    float std[NODE_PORTS];      /* state1 */
} msg_gas_state;

typedef struct PROTO_PACKED {
    uint8_t flags;              /* DEMAND_F_* */
    uint8_t level;              /* profile 1-3, 0 none */
    uint16_t flow_min, flow_max; /* m3/h of the profile (defaults resolved) */
    uint16_t flow;              /* m3/h wanted */
    uint8_t co2, rh, voc, nox;  /* demand 0-100 %, 0xFF off */
    uint8_t dry;                /* limit by dry air 0-100 % (100 = no limit), 0xFF off */
    uint16_t rh_c100;           /* %RH of the extract air used, 0xFFFF none */
} msg_demand;
typedef struct PROTO_PACKED {
    uint16_t day;               /* days since 1970-01-01 (local), 0 = unknown (no RTC) */
    uint8_t stored;             /* 1 = the day had enough readings and went into the baseline */
    uint16_t min_ppm;           /* lowest 10 min mean (raw), 0xFFFF = none */
    uint16_t decay_ppm;         /* mean outdoor estimate from decay curves (raw), 0xFFFF = none */
    uint16_t baseline;          /* after this day, 0xFFFF = not yet */
    uint8_t baseline_src;
    int16_t offset;             /* after this day */
    uint8_t serial[6];
} msg_co2_day;
enum co2_event_code {
    CO2_EV_FRC_OK = 1,          /* value = FRC correction in ppm, ref = reference */
    CO2_EV_FRC_FAILED = 2,      /* sensor answered 0xFFFF (not operated before, datasheet 3.7.1) */
    CO2_EV_FRC_UNSTABLE = 3,    /* value did not become stable within the time limit */
    CO2_EV_FRC_ABORTED = 4,     /* CMD_CO2_ABORT or sensor lost */
    CO2_EV_SENSOR_NEW = 5,      /* other serial number on the control port: baseline restarted */
    CO2_EV_RESET = 6,           /* CMD_CO2_RESET */
    CO2_EV_OFFSET = 7,          /* offset changed at the end of a day; value = new offset */
};
typedef struct PROTO_PACKED {
    uint8_t code;               /* co2_event_code */
    uint8_t port;
    int16_t value;
    uint16_t ref_ppm;
    uint16_t day;               /* as msg_co2_day.day */
    uint8_t serial[6];
} msg_co2_event;

#endif
