/*
 * Settings and timer programs in the AVR flash, calibration data, operating hours, CO2 baseline and the factory reset
 * stage in the EEPROM (512 bytes). Each block with magic + CRC.
 *
 * Flash (decision 17.11.2026: the EEPROM was full; settings and programs rarely change, the programs are hardly used
 * with home automation): two pages at the end of the flash (STORE_PAGE_A/B, lib/protocol.h), written in turn with a
 * sequence number; at power-up the valid page with the higher number counts, so a power failure while writing costs
 * at most the last change. A change is written STORE_DELAY_MS after the last one (sliders, remote control menu),
 * 10 000 erase cycles per page (datasheet AVR DA, flash endurance) are then plenty. While a page is erased and written
 * the CPU stalls for some milliseconds and received bytes are lost: EV_STORE_BEGIN tells the XIAO to hold back.
 * Self-programming needs the fuses BOOTSIZE/CODESIZE (STORE_FUSE_*): the firmware runs in the BOOT section, which
 * may write the APPCODE section behind it; without them INFO_STORE_FUSES is reported and the values hold until the
 * next power-up. The XIAO sets the fuses after flashing.
 * The level and the bypass state are not stored: after a power failure the unit starts at level 2 (like the
 * original), the bypass position is read back.
 *
 * Sources of the defaults (docs/firmware-analyse.md unless noted):
 *  - base flow 140 m3/h: Reg 1 = 14 (x 10 m3/h) on this unit; levels 70/100/130 %, supply = 95 % of exhaust.
 *  - bypass: opens if T1 < T3 - 2 K and T3 > Tmax and T1 > Tmin (manual p. 18: Tmax 20-30, Tmin 10-20 degC);
 *    run time per move 190 counts in the original code (actuator 75 s / 90 deg, Belimo CM230-L datasheet).
 *  - frost: T4 < +2 degC for 90 counts -> cycle; exhaust >= 1000 rpm, supply down to ~680 rpm until T4 > +8 degC.
 *  - supply air < 6 degC -> fans off for 60 min (Error 08, manual p. 20).
 *  - calibration pressures 50 / 35 Pa (manual p. 11), reference flows 200/160 (AP300) and 300/230 (AP450).
 *  - fallback speeds without calibration: level 2 = 1850 / 2010 rpm (docs/mainboard-konzept.md, start values
 *    from measurements on a unit).
 *  - weekly calibration Monday 10:00 (manual p. 11).
 *  - fan controller gains: own estimate (output ~210 at ~2800 rpm, docs/firmware-analyse.md), to be tuned.
 *  - CO2 limits: 1000 ppm by day (Umweltbundesamt, Leitwerte fuer Kohlendioxid in der Innenraumluft, 2008: below
 *    1000 ppm harmless, 1000-2000 ppm conspicuous, above 2000 ppm unacceptable); 1400 ppm at night: own choice in the
 *    conspicuous range, so that the night maximum (level 2) suffices for two sleepers in a bedroom with about
 *    30 m3/h supply. Outdoor level 425 ppm (global mean 2025/26 about 425-428 ppm, NOAA GML / global-warming.org,
 *    checked 17.11.2026).
 *  - Night 22:00-06:30, pre-ventilation 60 min (about one time constant V/Q of a 30 m3 bedroom at 30 m3/h), night
 *    flows level 1..level 2, day maximum level 3: own choices (decision 17.11.2026: no level 3 at night).
 *  - Volume unknown: 2 x base flow, i.e. 0.5 air changes per hour; only the reaction time depends on it.
 *
 */
#include "settings.h"

#include <avr/cpufunc.h>
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <string.h>
#include <util/delay.h>

#include "crc.h"
#include "proto.h"
#include "systick.h"
#include "uart.h"

typedef struct {
    int32_t def, min, max;      /* min/max: limits of the original (remote control menu, manual) */
    int32_t fmin, fmax;         /* wider technical limits for CMD_SET_CONFIG_FORCE; 0/0 = same as min/max */
} cfg_meta;

static const cfg_meta META[CFG_COUNT] = {
    [CFG_VARIANT] = {0, 0, 1},
    [CFG_BASE_FLOW] = {140, 80, 350},
    [CFG_LEVEL1_PCT] = {70, 30, 100},
    [CFG_LEVEL3_PCT] = {130, 100, 160},
    [CFG_SUPPLY_RATIO_PCT] = {95, 80, 110},
    [CFG_FALLBACK_LEVEL] = {2, 0, 3},
    [CFG_LINK_TIMEOUT_S] = {300, 0, 86400},
    [CFG_BYPASS_ENABLED] = {1, 0, 1},
    /* original limits (manual p. 18, remote control menu): T max 20-30 degC, T min 10-20 degC; force: 15-35 / 5-25 */
    [CFG_BYPASS_TMAX] = {250, 200, 300, 150, 350},
    [CFG_BYPASS_TMIN] = {150, 100, 200, 50, 250},
    /* measured 191 s (capture 03.12.2026); down to 5 s for short service/test moves of the motor */
    [CFG_BYPASS_RUNTIME_S] = {190, 5, 300},
    [CFG_FROST_ON] = {20, -50, 80},
    [CFG_FROST_OFF] = {80, 30, 150},
    [CFG_FROST_DELAY_S] = {5400, 0, 10800}, /* original: 90 min (XDATA 0x0145 = 0x5A, minute steps; 13.12.2026) */
    [CFG_FROST_SUPPLY_MIN_RPM] = {680, 0, 1500},
    [CFG_FROST_EXHAUST_MIN_RPM] = {1000, 600, 2500},
    [CFG_SUPPLY_COLD] = {60, 0, 120},
    [CFG_SUPPLY_COLD_OFF_MIN] = {60, 5, 240},
    [CFG_HEATER_ENABLED] = {0, 0, 1},
    [CFG_HEATER_T1_ON] = {0, -100, 100},
    [CFG_HEATER_T4_TARGET] = {30, 0, 100},           /* unused */
    [CFG_HEATER_MIN_SUPPLY_RPM] = {1300, 600, 3000}, /* original XDATA 0x00E4: 1300 (AP300), 1100 / 1150 others */
    [CFG_FALLBACK_RPM_EXHAUST] = {1850, 600, 3200},
    [CFG_FALLBACK_RPM_SUPPLY] = {2010, 600, 3200},
    [CFG_FAN_FF_GAIN] = {75, 0, 150},
    [CFG_FAN_KP] = {20, 0, 500},
    [CFG_FAN_KI] = {40, 0, 500},
    [CFG_FAN_MIN_OUTPUT] = {31, 0, 120}, /* 12 % duty: the fan needs at least 10 % to run (fan.c) */
    [CFG_FAN_MAX_RPM] = {3200, 1500, 3600},
    [CFG_FILTER_WARN_PCT] = {15, 5, 50},
    [CFG_BUZZER_ENABLED] = {1, 0, 1},
    [CFG_BUZZER_REPEAT_MIN] = {30, 0, 1440},
    [CFG_PRESSURE_SOURCE] = {0, 0, 3},
    [CFG_CAL_DP_HIGH] = {500, 100, 1500},
    [CFG_CAL_DP_LOW] = {350, 100, 1500},
    [CFG_SDP_INVERT] = {0, 0, 3},
    [CFG_REPORT_PERIOD_MS] = {1000, 200, 10000},
    [CFG_WEEKLY_CAL] = {1, 0, 1},
    [CFG_WEEKLY_CAL_DAY] = {1, 0, 6},
    [CFG_WEEKLY_CAL_HOUR] = {10, 0, 23},
    [CFG_SCHEDULE_ENABLED] = {1, 0, 1},
    [CFG_RADIO_ADDR] = {0xFAFA, 0, 0xFFFF}, /* original: 0xFA in Reg 5 and 6 if no valid address is stored */
    [CFG_FIREPLACE] = {0, 0, 4},           /* remote control: 0/1 (capture), factory value 4 */
    [CFG_STANDBY_H] = {2, 0, 24},          /* the remote control writes 2 ("2-hour standby", manual p. 13) */
    [CFG_CTRL_FUNCS] = {CTRL_F_ALL, 0, CTRL_F_ALL},
    [CFG_CO2_OUTDOOR] = {425, 350, 600},
    [CFG_CO2_PORT] = {-1, -1, NODE_PORTS - 1},
    [CFG_STARTUP_DELAY_S] = {60, 2, 600}, /* own addition (user 05.12.2026): time to close the housing */
    [CFG_SENSOR_MAP] = {SMAP_DEFAULT, 0, 0x000F7FFFL}, /* own addition 10.12.2026: places of J30-J34, T1-T4 source */
    [CFG_REMOTE_VIEW] = {0, 0, 0x3FFFFFFFL},           /* own addition 10.12.2026: what the remote control shows */
    /* demand mode (own addition 10.12.2026, user): profiles night / normal / airing; 0 = off or default */
    [CFG_DEMAND] = {0, 0, 1},
#define PROFILE(l, co2, rhmax)                                                                                     \
    [CFG_PROF(l, PROF_FLOW_MIN)] = {0, 0, 400}, [CFG_PROF(l, PROF_FLOW_MAX)] = {0, 0, 400},                         \
    [CFG_PROF(l, PROF_CO2)] = {co2, 0, 2000}, [CFG_PROF(l, PROF_RH_MAX)] = {rhmax, 0, 95},                          \
    [CFG_PROF(l, PROF_RH_MIN)] = {0, 0, 95}, [CFG_PROF(l, PROF_VOC)] = {0, 0, 500}, [CFG_PROF(l, PROF_NOX)] = {0, 0, 500}
    PROFILE(1, 1000, 70),
    PROFILE(2, 750, 65),         /* user 10.12.2026 */
    PROFILE(3, 1, 0),            /* 1 = towards the outdoor level (CFG_CO2_OUTDOOR), user 10.12.2026 */
#undef PROFILE
    [CFG_BYPASS_DEW] = {1, 0, 1},
    [CFG_BYPASS_DEW_MARGIN] = {0, -50, 50},
    [CFG_BYPASS_GOAL] = {0, 0, 1},
    [CFG_HX_TYPE] = {0, 0, 1},
    [CFG_DEMAND_PA_MAX] = {500, 0, 1500},
    [CFG_DEMAND_CURVE] = {3, 0, 4},
    /* J8 (own addition 12.12.2026, user): default as the original, pin 2 / 4 to +12 V = level 1 / 3 */
    [CFG_J8_AQ_MODE] = {J8_MODE_CONTACT, 0, 2},
    [CFG_J8_RH_MODE] = {J8_MODE_CONTACT, 0, 2},
    [CFG_J8_AQ_FULL] = {2000, 500, 10000},
    [CFG_HEATER_T2_TARGET] = {160, 50, 300},
    [CFG_KINDLE_MIN] = {15, 5, 60},
    [CFG_SMOKE_VOC] = {250, 0, 500},     /* own addition 19.12.2026 (user): 0 = off */
    [CFG_SMOKE_CO2] = {300, 0, 1000},
    [CFG_J8_RH_FULL] = {100, 50, 100},
};
#define MAGIC_CAL 0x5032u
#define MAGIC_STORE 0x5046u

/* Flash page: header, programs, count config values, CRC directly behind the values (a later firmware with more
 * values reads the first CFG_COUNT, an older one with fewer takes defaults for the rest) */
typedef struct {
    uint16_t magic;
    uint8_t count;
    uint8_t reserved;
    uint32_t seq;
    uint8_t prog[SCHEDULE_ENTRIES * 6]; /* timer programs in the byte order of the original (Reg 512 ff.) */
    int32_t v[CFG_COUNT];
    uint16_t crc;
} store_rec;
#define STORE_HDR (8u + SCHEDULE_ENTRIES * 6u)
#define STORE_OLD_COUNT 89u /* layout before 11.12.2026 (page_read) */
#define STORE_MAX_COUNT ((512u - STORE_HDR - 2u) / 4u)
_Static_assert(sizeof(store_rec) <= 512 && !(sizeof(store_rec) & 1u), "store record: one page, whole words");
_Static_assert(STORE_HDR == __builtin_offsetof(store_rec, v), "store layout");
#define STORE_DELAY_MS 3000u

typedef struct {
    uint16_t magic;
    calibration_data d;
    uint16_t crc;
} cal_block;

/* EEPROM layout: fixed addresses */
#define EE_CAL ((void *)0x0000)
/* 0x0020-0x016F free (settings and programs are in the flash) */
#define EE_HOURS ((uint32_t *)0x0170) /* operating hours ring, HOURS_CELLS x 4 bytes, up to 0x018F */
#define HOURS_CELLS 8u /* each cell written every 8 h: 100 000 cycles = 800 000 h, about 91 years */
#define EE_CO2 ((void *)0x0190)  /* CO2 baseline (co2.c), EE_CO2_MAX bytes, up to 0x01EF */
#define EE_DEMAND ((uint8_t *)0x01F1) /* CFG_DEMAND: 0xD0 | value (erased 0xFF = flash value / default) */
#define EE_FRST ((uint8_t *)0x01F0)  /* factory reset stage: 0xA0 | stage (erased EEPROM reads 0xFF = none) */
_Static_assert(sizeof(cal_block) <= 0x20, "calibration block too large");

void co2_ee_read(void *d, uint8_t len) { eeprom_read_block(d, EE_CO2, len); }
void co2_ee_write(const void *d, uint8_t len)
{
    /* after an FRC or a reset most bytes change: write in pieces and keep the watchdog (~1 s) quiet */
    for (uint8_t o = 0; o < len; o = (uint8_t)(o + 8u)) {
        __asm__ __volatile__("wdr");
        eeprom_update_block((const uint8_t *)d + o, (uint8_t *)EE_CO2 + o, (uint8_t)(len - o) < 8u ? (uint8_t)(len - o) : 8u);
    }
}

static store_rec sr;   /* values and programs, image of the flash page */
#define cv sr.v
static cal_block calb;
static bool defaults_loaded;
static bool store_dirty;
static uint32_t store_change_ms;
static uint8_t store_state; /* 0 idle, 1 EV_STORE_BEGIN sent */
static uint32_t store_begin_ms;

static uint16_t block_crc(const void *b, size_t len_without_crc) { return crc16_ccitt(0xFFFF, b, len_without_crc); }

#define LOAD(blk, addr, magicval)                                                                                    \
    (eeprom_read_block(&(blk), (addr), sizeof(blk)),                                                                 \
     (blk).magic == (magicval) && (blk).crc == block_crc(&(blk), sizeof(blk) - 2u))
#define SAVE(blk, addr, magicval)                                                                                    \
    do {                                                                                                             \
        (blk).magic = (magicval);                                                                                    \
        (blk).crc = block_crc(&(blk), sizeof(blk) - 2u);                                                             \
        eeprom_update_block(&(blk), (addr), sizeof(blk));                                                            \
    } while (0)

static int32_t cfg_lo(uint8_t id, bool force) { return force && (META[id].fmin || META[id].fmax) ? META[id].fmin : META[id].min; }
static int32_t cfg_hi(uint8_t id, bool force) { return force && (META[id].fmin || META[id].fmax) ? META[id].fmax : META[id].max; }

void cfg_meta_get(uint8_t id, int32_t out[5])
{
    out[0] = META[id].def;
    out[1] = cfg_lo(id, false);
    out[2] = cfg_hi(id, false);
    out[3] = cfg_lo(id, true);
    out[4] = cfg_hi(id, true);
}


/* ---------------------------------------------------------------- flash pages */
bool store_fuses_ok(void) { return FUSE_BOOTSIZE == STORE_FUSE_BOOTSIZE && FUSE_CODESIZE == STORE_FUSE_CODESIZE; }

static void nvm_wait(void)
{
    while (NVMCTRL.STATUS & (NVMCTRL_FBUSY_bm | NVMCTRL_EEBUSY_bm))
        ;
}

static void nvm_cmd(uint8_t cmd)
{
    nvm_wait();
    _PROTECTED_WRITE_SPM(NVMCTRL.CTRLA, NVMCTRL_CMD_NONE_gc); /* a command change goes over NOCMD */
    if (cmd != NVMCTRL_CMD_NONE_gc)
        _PROTECTED_WRITE_SPM(NVMCTRL.CTRLA, cmd);
}

/* SPM with RAMPZ:Z; the CPU stalls until the flash is ready again (page erase: milliseconds) */
static void spm_word(uint32_t a, uint16_t w)
{
    uint8_t sreg = SREG;
    cli();
    RAMPZ = (uint8_t)(a >> 16);
    __asm__ __volatile__("movw r0, %A1\n\tspm\n\tclr r1" : : "z"((uint16_t)a), "r"(w) : "r0", "memory");
    RAMPZ = 0;
    SREG = sreg;
}

/* 0 = written and verified, 1 = error */
static uint8_t page_write(uint32_t page, const uint8_t *d, uint16_t n)
{
    nvm_cmd(NVMCTRL_CMD_FLPER_gc);
    spm_word(page, 0xFFFF); /* any write into the page erases it */
    nvm_cmd(NVMCTRL_CMD_FLWR_gc);
    for (uint16_t i = 0; i < n; i = (uint16_t)(i + 2u)) {
        __asm__ __volatile__("wdr");
        spm_word(page + i, (uint16_t)(d[i] | (uint16_t)d[i + 1u] << 8));
    }
    nvm_wait();
    bool err = NVMCTRL.STATUS & NVMCTRL_ERROR_gm; /* e.g. ILLEGALSADDR: section not writable (fuses) */
    nvm_cmd(NVMCTRL_CMD_NONE_gc);
    if (err)
        return 1;
    for (uint16_t i = 0; i < n; i++)
        if (pgm_read_byte_far(page + i) != d[i])
            return 1;
    return 0;
}

static void store_mark(void);

/* sequence number of a valid page, 0 = none; with load: values and programs into sr */
static uint32_t page_read(uint32_t page, bool load)
{
    store_rec h;
    memcpy_PF(&h, page, 8);
    if (h.magic != MAGIC_STORE || !h.count || h.count > STORE_MAX_COUNT || h.seq == 0 || h.seq == 0xFFFFFFFFul)
        return 0;
    uint16_t len = (uint16_t)(STORE_HDR + 4u * h.count), crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++) {
        uint8_t b = pgm_read_byte_far(page + i);
        crc = crc16_ccitt(crc, &b, 1);
    }
    if (pgm_read_word_far(page + len) != crc)
        return 0;
    if (load) {
        uint8_t n = h.count < CFG_COUNT ? h.count : CFG_COUNT;
        memcpy_PF(sr.prog, page + 8u, sizeof sr.prog);
        if (h.count == STORE_OLD_COUNT) {
            /* layout before 11.12.2026 (89 values): ids 45, 46 and 49-57 (day/night CO2 functions) removed, the rest
             * moved down; only one unit ran it, remove this with the next layout change */
            for (uint8_t i = 0; i < CFG_COUNT; i++) {
                uint8_t old = i < 45 ? i : i < 47 ? (uint8_t)(i + 2) : (uint8_t)(i + 11);
                memcpy_PF(&sr.v[i], page + STORE_HDR + 4u * old, 4);
            }
            sr.v[CFG_CTRL_FUNCS] = (sr.v[CFG_CTRL_FUNCS] & 0x02) ? CTRL_F_BASELINE : 0;
            n = CFG_COUNT;
            store_mark(); /* written again in the new layout */
        } else {
            memcpy_PF(sr.v, page + STORE_HDR, 4u * n);
        }
        for (uint8_t i = n; i < CFG_COUNT; i++)
            cv[i] = META[i].def;
        sr.seq = h.seq;
    }
    return h.seq;
}

static void store_mark(void)
{
    store_dirty = true;
    store_change_ms = millis();
}

static uint8_t store_write(void)
{
    if (!store_fuses_ok())
        return 2;
    uint32_t a = page_read(STORE_PAGE_A, false), b = page_read(STORE_PAGE_B, false);
    uint32_t page = a >= b ? STORE_PAGE_B : STORE_PAGE_A; /* overwrite the older page */
    sr.magic = MAGIC_STORE;
    sr.count = CFG_COUNT;
    sr.reserved = 0;
    sr.seq = (a > b ? a : b) + 1u;
    sr.crc = crc16_ccitt(0xFFFF, (const uint8_t *)&sr, sizeof sr - 2u);
    return page_write(page, (const uint8_t *)&sr, sizeof sr);
}

static void send_store_event(uint8_t code, int32_t arg)
{
    msg_event e = {code, arg};
    proto_send(MSG_EVENT, &e, sizeof e);
}

void settings_task(uint32_t now_ms)
{
    if (!store_dirty)
        return;
    if (store_state == 0) {
        if ((uint32_t)(now_ms - store_change_ms) < STORE_DELAY_MS)
            return;
        if (!store_fuses_ok()) { /* reported in msg_info; keep the values in RAM */
            store_dirty = false;
            send_store_event(EV_STORE_END, 2);
            return;
        }
        send_store_event(EV_STORE_BEGIN, STORE_PAUSE_MS);
        store_state = 1;
        store_begin_ms = now_ms;
        return;
    }
    /* the begin message is out (sending buffer empty) and the XIAO had STORE_PAUSE_MS to hold back */
    if (!uart_tx_empty() || (uint32_t)(now_ms - store_begin_ms) < STORE_PAUSE_MS)
        return;
    _delay_us(30); /* the last byte leaves the shift register */
    store_dirty = false; /* a change during the write marks it again */
    store_state = 0;
    send_store_event(EV_STORE_END, store_write());
}

void cfg_defaults(void)
{
    for (uint8_t i = 0; i < CFG_COUNT; i++)
        cv[i] = META[i].def;
    eeprom_update_byte(EE_DEMAND, 0xFF);
    store_mark();
}

void settings_load(void)
{
    defaults_loaded = false;
    uint32_t a = page_read(STORE_PAGE_A, false), b = page_read(STORE_PAGE_B, false);
    if (a || b) {
        page_read(a > b ? STORE_PAGE_A : STORE_PAGE_B, true);
    } else {
        /* new or erased AVR: defaults, written to the flash, so the AVR also runs alone; a XIAO with a backup
         * restores it afterwards (INFO_DEFAULTS) */
        for (uint8_t i = 0; i < CFG_COUNT; i++)
            cv[i] = META[i].def;
        memset(sr.prog, 0, sizeof sr.prog); /* no programs: the level of the remote control around the clock */
        defaults_loaded = true;
        store_mark();
    }
    for (uint8_t i = 0; i < CFG_COUNT; i++) /* range check, e.g. after a firmware update with new limits */
        if (cv[i] < cfg_lo(i, true) || cv[i] > cfg_hi(i, true))
            cv[i] = META[i].def;
    {
        uint8_t d = eeprom_read_byte(EE_DEMAND);
        if ((d & 0xF0u) == 0xD0u && (d & 0x0Fu) <= 1u)
            cv[CFG_DEMAND] = d & 0x0Fu;
    }
    if (!LOAD(calb, EE_CAL, MAGIC_CAL)) {
        memset(&calb.d, 0, sizeof calb.d);
        calb.d.status = CAL_NONE;
        SAVE(calb, EE_CAL, MAGIC_CAL);
    }
}

void schedule_defaults(void)
{
    memset(sr.prog, 0, sizeof sr.prog);
    store_mark();
}

void calibration_clear(void)
{
    memset(&calb.d, 0, sizeof calb.d);
    calb.d.status = CAL_NONE;
    calibration_save();
}

uint8_t frst_stage(void)
{
    uint8_t v = eeprom_read_byte(EE_FRST);
    return (v & 0xF0u) == 0xA0u ? (uint8_t)(v & 0x0Fu) : 0u;
}

void frst_set_stage(uint8_t stage)
{
    eeprom_update_byte(EE_FRST, (uint8_t)(0xA0u | (stage & 0x0Fu)));
}

/*
 * Operating hours, wear-levelled over the EEPROM (100k cycles per cell): every hour the counter is written to the next
 * of HOURS_CELLS cells. Each cell is written only every 8 hours -> 100k cycles last for about 91 years. A cell holds the hours in the low
 * 24 bits and a CRC-8 of them in the high byte; at power-up the highest valid value wins. An interrupted write
 * leaves an invalid cell and costs at most one hour.
 */
static uint32_t hours, hours_ms_acc, hours_last_ms;
static uint8_t hours_next;
static bool hours_loaded;

static uint8_t hours_crc(uint32_t h)
{
    uint8_t b[3] = {(uint8_t)h, (uint8_t)(h >> 8), (uint8_t)(h >> 16)};
    return crc8_sensirion(b, 3);
}

static void hours_load(void)
{
    uint8_t best = HOURS_CELLS - 1u;
    bool found = false;
    hours = 0;
    for (uint8_t i = 0; i < HOURS_CELLS; i++) {
        uint32_t v = eeprom_read_dword(EE_HOURS + i);
        uint32_t h = v & 0x00FFFFFFul;
        if (v == 0xFFFFFFFFul || (uint8_t)(v >> 24) != hours_crc(h))
            continue;
        if (!found || h > hours) {
            hours = h;
            best = i;
            found = true;
        }
    }
    hours_next = (uint8_t)((best + 1u) % HOURS_CELLS);
    hours_loaded = true;
}

void hours_task(uint32_t now_ms)
{
    if (!hours_loaded) {
        hours_load();
        hours_last_ms = now_ms;
    }
    hours_ms_acc += now_ms - hours_last_ms;
    hours_last_ms = now_ms;
    if (hours_ms_acc < 3600000ul)
        return;
    hours_ms_acc -= 3600000ul;
    if (hours < 0x00FFFFFFul)
        hours++;
    eeprom_update_dword(EE_HOURS + hours_next, ((uint32_t)hours_crc(hours) << 24) | hours);
    hours_next = (uint8_t)((hours_next + 1u) % HOURS_CELLS);
}

void hours_set(uint32_t h)
{
    if (!hours_loaded)
        hours_load();
    if (h > 0x00FFFFFFul)
        h = 0x00FFFFFFul;
    if (h < hours) /* the highest valid cell wins at power-up: clear the ring before writing a lower value */
        for (uint8_t i = 0; i < HOURS_CELLS; i++) {
            __asm__ __volatile__("wdr"); /* up to 128 bytes of EEPROM writes */
            eeprom_update_dword(EE_HOURS + i, 0xFFFFFFFFul);
        }
    hours = h;
    hours_ms_acc = 0;
    eeprom_update_dword(EE_HOURS + hours_next, ((uint32_t)hours_crc(hours) << 24) | hours);
    hours_next = (uint8_t)((hours_next + 1u) % HOURS_CELLS);
}

uint32_t hours_get(void)
{
    if (!hours_loaded)
        hours_load();
    return hours;
}

uint16_t service_left_h(void)
{
    /* Never calibrated: the countdown has not started. The original loads it with 9000 h at power-up in this case
     * (0x183D) and shows no filter message; "not calibrated" is reported on its own (Reg 26 = 0x08, Error 01). */
    if (calb.d.status != CAL_OK)
        return SERVICE_INTERVAL_H;
    uint32_t used = hours_get() - calb.d.service_start_h;
    return used >= SERVICE_INTERVAL_H ? 0 : (uint16_t)(SERVICE_INTERVAL_H - used);
}

void service_restart(void)
{
    calb.d.service_start_h = hours_get();
    calibration_save();
}

bool settings_defaults_loaded(void) { return defaults_loaded; }

int32_t cfg(uint8_t id) { return id < CFG_COUNT ? cv[id] : 0; }

bool cfg_outside_original(void)
{
    for (uint8_t i = 0; i < CFG_COUNT; i++)
        if (cv[i] < META[i].min || cv[i] > META[i].max)
            return true;
    return false;
}

int32_t cfg_original(uint8_t id)
{
    int32_t v = cfg(id);
    if (id >= CFG_COUNT)
        return v;
    return v < META[id].min ? META[id].min : v > META[id].max ? META[id].max : v;
}

uint8_t cfg_set(uint8_t id, int32_t value) { return cfg_set_ex(id, value, false); }

uint8_t cfg_set_ex(uint8_t id, int32_t value, bool force)
{
    if (id >= CFG_COUNT)
        return RES_BAD_VALUE;
    if (value < cfg_lo(id, force) || value > cfg_hi(id, force))
        return RES_BAD_VALUE;
    if (id == CFG_DEMAND) { /* switched often (Home Assistant): EEPROM instead of the flash page */
        cv[id] = value;
        eeprom_update_byte(EE_DEMAND, (uint8_t)(0xD0u | (uint8_t)value));
        return RES_OK;
    }
    if (cv[id] != value) {
        cv[id] = value;
        store_mark();
    }
    return RES_OK;
}

calibration_data *calibration(void) { return &calb.d; }
void calibration_save(void) { SAVE(calb, EE_CAL, MAGIC_CAL); }

uint8_t *programs(void) { return sr.prog; }

uint16_t settings_crc(void)
{
    uint16_t c = crc16_ccitt(0xFFFF, (const uint8_t *)cv, sizeof cv);
    return crc16_ccitt(c, sr.prog, sizeof sr.prog);
}
void schedule_save(void) { store_mark(); }

