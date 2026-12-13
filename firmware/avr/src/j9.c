/*
 * J9 Modbus slave and register model of the original mainboard. Values and meanings: P300 repository
 * docs/modbus.md (captures, analysis of the original firmware).
 */
#include "j9.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <string.h>

#include "board.h"
#include "co2.h"
#include "control.h"
#include "modbus_rtu.h"
#include "p300_regs.h"
#include "proto.h"
#include "sensors.h"
#include "settings.h"
#include "systick.h"

#define J9_BAUD 4800UL
#define BAUD_REG ((uint16_t)((64UL * F_CPU + 8UL * J9_BAUD) / (16UL * J9_BAUD)))

static volatile mb_rx rx;
static uint8_t tx_buf[MB_MAX_FRAME];
static volatile uint16_t tx_len, tx_pos;

/* snapshot of the measured values for one request */
static msg_status st;
static msg_fans fa;
static msg_temps te;
static msg_pressure pr;

ISR(USART2_RXC_vect)
{
    uint8_t b = USART2.RXDATAL;
    mb_rx_byte((mb_rx *)&rx, b, millis());
}

ISR(USART2_DRE_vect)
{
    if (tx_pos < tx_len) {
        USART2.TXDATAL = tx_buf[tx_pos++];
    } else {
        USART2.CTRLA &= (uint8_t)~USART_DREIE_bm;
    }
}

void j9_init(void)
{
    PORTF.OUTSET = J9_TX_bm;
    PORTF.DIRSET = J9_TX_bm;
    PORTF.DIRCLR = J9_RX_bm;
    USART2.BAUD = BAUD_REG;
    USART2.CTRLC = USART_CHSIZE_8BIT_gc; /* 8N1, asynchronous */
    USART2.CTRLA = USART_RXCIE_bm;
    USART2.CTRLB = USART_TXEN_bm | USART_RXEN_bm;
}

void j9_refresh(void)
{
    control_fill_status(&st);
    control_fill_fans(&fa);
    control_fill_temps(&te);
    control_fill_pressure(&pr);
}

static uint8_t clamp8(int32_t v) { return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v; }

/* temperature of measuring point T1-T4 as chosen in CFG_SENSOR_MAP (NTC or the SHT45 at its place), 0.01 degC */
static int16_t point_t(uint8_t i)
{
    int16_t s;
    if ((cfg(CFG_SENSOR_MAP) & SMAP_SHT_BIT(i)) && sht45_at_place((uint8_t)(i + 1), &s, NULL))
        return s;
    return te.t[i];
}

/* value of a remote control field (CFG_REMOTE_VIEW code) in 1/100 of its unit (degC, %RH, m3/h); false = missing */
static bool view_value(uint8_t code, int32_t *v)
{
    int16_t t;
    uint16_t rh;
    if (code >= RVIEW_POINT_T && code < RVIEW_POINT_T + 4) {
        t = point_t((uint8_t)(code - RVIEW_POINT_T));
    } else if (code >= RVIEW_RH && code < RVIEW_RH + 4) {
        if (!sht45_at_place((uint8_t)(code - RVIEW_RH + 1), NULL, &rh))
            return false;
        *v = rh;
        return true;
    } else if (code >= RVIEW_NTC && code < RVIEW_NTC + 4) {
        t = te.t[code - RVIEW_NTC];
    } else if (code >= RVIEW_SHT_T && code < RVIEW_SHT_T + 4) {
        if (!sht45_at_place((uint8_t)(code - RVIEW_SHT_T + 1), &t, NULL))
            return false;
    } else if (code == RVIEW_FLOW_EXHAUST || code == RVIEW_FLOW_SUPPLY) {
        *v = (int32_t)(code == RVIEW_FLOW_EXHAUST ? fa.flow_exhaust : fa.flow_supply) * 100;
        return true;
    } else if (code == RVIEW_RPM_EXHAUST || code == RVIEW_RPM_SUPPLY) {
        *v = (int32_t)(code == RVIEW_RPM_EXHAUST ? fa.rpm_exhaust : fa.rpm_supply) * 10; /* shown as rpm / 10 */
        return true;
    } else if (code == RVIEW_HR_SUPPLY || code == RVIEW_HR_EXTRACT) {
        /* as the XIAO (device.h device_heat_recovery): fans running, T3 - T1 >= 8 K */
        int16_t p[4];
        for (uint8_t i = 0; i < 4; i++)
            if ((p[i] = point_t(i)) == PROTO_INVALID_I16)
                return false;
        int32_t dt = (int32_t)p[2] - p[0];
        if (fa.rpm_exhaust < 500 || fa.rpm_supply < 500 || dt < 800)
            return false;
        int32_t n = code == RVIEW_HR_SUPPLY ? (int32_t)p[1] - p[0] : (int32_t)p[2] - p[3];
        *v = (n * 10000 + dt / 2) / dt;
        return true;
    } else if (code == RVIEW_CO2) {
        uint16_t c = co2_ppm(millis());
        if (!c)
            return false;
        *v = (int32_t)c * 10; /* shown as ppm / 10 */
        return true;
    } else if (code == RVIEW_PA_EXHAUST || code == RVIEW_PA_SUPPLY) {
        int32_t s = code == RVIEW_PA_EXHAUST ? pr.sdp_exhaust : pr.sdp_supply;
        if (s == PROTO_INVALID_I32)
            s = code == RVIEW_PA_EXHAUST ? pr.j7_exhaust : pr.j7_supply;
        if (s == PROTO_INVALID_I32)
            return false;
        *v = (s < 0 ? -s : s) / 10; /* mPa -> 1/100 Pa */
        return true;
    } else {
        return false;
    }
    if (t == PROTO_INVALID_I16)
        return false;
    *v = t;
    return true;
}

/* Reg 16-21: fields T1-T4 (whole units, int8, 0x80 = missing) and S1/S2 (value / 2, the remote shows x 2) */
static uint8_t view_reg(uint8_t field)
{
    uint8_t code = RVIEW_FIELD(cfg(CFG_REMOTE_VIEW), field);
    /* T1-T4 show temperatures (int8 degC), S1/S2 three digits: humidity or flow; anything else -> default */
    bool temp = (code >= RVIEW_POINT_T && code < RVIEW_RH) || (code >= RVIEW_NTC && code < RVIEW_FLOW_EXHAUST);
    if (code == RVIEW_DEFAULT || code >= RVIEW_COUNT || (field < 4) != temp)
        code = field < 4 ? (uint8_t)(RVIEW_POINT_T + field) : field == 4 ? RVIEW_FLOW_EXHAUST : RVIEW_FLOW_SUPPLY;
    int32_t v;
    bool ok = view_value(code, &v);
    if (field >= 4)
        return ok ? clamp8((v + 100) / 200) : 0; /* rounded to the step of 2 */
    if (!ok)
        return 0x80;
    int32_t c = (v >= 0 ? v + 50 : v - 50) / 100;
    return (uint8_t)(int8_t)(c < -127 ? -127 : c > 127 ? 127 : c);
}

/* Reg 26 like the original (state function 0x0060 ff.): later rules take precedence */
static uint8_t p300_state(void)
{
    const p300_remote *r = control_remote();
    calibration_data *c = calibration();
    if (r->sos)
        return P300_ST_SOS;
    switch (st.state) {
    case STATE_CALIBRATION:
        return c->status == CAL_OK ? P300_ST_CAL_WEEKLY : P300_ST_CAL_INITIAL;
    case STATE_SUPPLY_COLD:
        return P300_ST_SUPPLY_COLD;
    case STATE_FROST:
        return P300_ST_FROST;
    case STATE_FROST_STOP:
        return P300_ST_FROST_OFF;
    case STATE_FAN_FAULT:
        return P300_ST_LOCKED;
    default:
        break;
    }
    if (c->status == CAL_FAILED)
        return P300_ST_CAL_FAILED;
    if (c->status == CAL_NONE)
        return P300_ST_UNCALIBRATED; /* the remote control shows Error 01: a calibration is needed */
    if (r->summer)
        return P300_ST_SUMMER;
    if (st.state == STATE_OFF)
        return P300_ST_OFF;
    return P300_ST_NORMAL;
}

static uint8_t cal_status(void)
{
    calibration_data *c = calibration();
    if (st.state == STATE_CALIBRATION)
        return c->status == CAL_OK ? 4 : 2;
    return c->status == CAL_OK ? 3 : c->status == CAL_FAILED ? 6 : 0;
}

static void clock_regs(uint8_t *wd, uint8_t *h, uint8_t *m)
{
    *wd = *h = *m = 0;
    if (!rtc_time_valid())
        return;
    uint32_t t = rtc_now();
    *wd = (uint8_t)(1u << ((t / 86400u + 3u) % 7u)); /* Monday = 0x01 */
    *h = (uint8_t)((t % 86400u) / 3600u);
    *m = (uint8_t)((t % 3600u) / 60u);
}

static uint8_t pair_hi, pair_lo; /* Reg 92 / 93: address to be stored with Reg 47 = 153 (pairing, see j9_write) */

int16_t j9_read(uint16_t a)
{
    const p300_remote *r = control_remote();
    if (a >= P300_PROG_BASE && a < P300_PROG_BASE + P300_PROGRAMS * P300_PROG_SIZE)
        return (&r->programs[0][0])[a - P300_PROG_BASE];
    calibration_data *c = calibration();
    uint8_t wd, h, m;
    switch (a) {
    case P300_REG_LEVEL: return r->level;
    case P300_REG_BASE_FLOW: return clamp8(cfg(CFG_BASE_FLOW) / 10);
    case P300_REG_WEEKDAY: clock_regs(&wd, &h, &m); return wd;
    case P300_REG_HOUR: clock_regs(&wd, &h, &m); return h;
    case P300_REG_MINUTE: clock_regs(&wd, &h, &m); return m;
    case P300_REG_RADIO_HI: return (uint8_t)(cfg(CFG_RADIO_ADDR) >> 8);
    case P300_REG_RADIO_LO: return (uint8_t)cfg(CFG_RADIO_ADDR);
    case P300_REG_COMMAND: return r->command;
    case P300_REG_VARIANT: return cfg(CFG_VARIANT) ? 2 : 0; /* original: 0 = AP300, 2 = AP450 */
    case P300_REG_FIREPLACE: return (uint8_t)cfg(CFG_FIREPLACE);
    case P300_REG_BYPASS_TMAX: return clamp8(cfg(CFG_BYPASS_TMAX) / 10);
    case P300_REG_BYPASS_TMIN: return clamp8(cfg(CFG_BYPASS_TMIN) / 10);
    case 16: case 17: case 18: case 19: /* T1-T4, CFG_REMOTE_VIEW */
    case P300_REG_FLOW_EXHAUST: case P300_REG_FLOW_SUPPLY: return view_reg((uint8_t)(a - 16));
    case P300_REG_CAL_POINT: return st.state == STATE_CALIBRATION ? (c->point ? 2 : 0) : 2;
    case P300_REG_MESSAGE: /* filter symbol on the remote control, same two causes as the original */
        return (control_faults() & FAULT_BIT(FAULT_FILTER)) || service_left_h() == 0 ? P300_MSG_FILTER : P300_MSG_NONE;
    case P300_REG_HEATER_V: return clamp8(st.heater_mv / 1000);
    case P300_REG_CAL_STATUS: return cal_status();
    case P300_REG_STATE: return p300_state();
    case 27: case 28: return 8;  /* constant on the original */
    case 29: return 2;
    case P300_REG_BYPASS_PROG:
        return (uint8_t)((st.bypass_state == BYPASS_CLOSED ? 0 : P300_REG30_NOT_CLOSED) | p300_remote_reg30(r));
    case 31: return 1;
    case 33: return (uint8_t)(fa.rpm_exhaust >> 8);
    case 34: return (uint8_t)fa.rpm_exhaust;
    case 35: return (uint8_t)(fa.rpm_supply >> 8);
    case 36: return (uint8_t)fa.rpm_supply;
    case 40: return (uint8_t)(service_left_h() >> 8);
    case 41: return (uint8_t)service_left_h();
    case P300_REG_STANDBY_H: return (uint8_t)cfg(CFG_STANDBY_H);
    case P300_REG_REF1: return clamp8(c->ref_exhaust / 14);
    case P300_REG_REF2: return clamp8(c->ref_supply / 14);
    case 45: return (uint8_t)(hours_get() >> 8);
    case 46: return (uint8_t)hours_get();
    case 48: case 49: case 52: case 53: return 47; /* pressure set points of the original (~50 Pa high point) */
    case 50: case 51: case 54: case 55: return 33; /* ~35 Pa low point */
    case 58: return fa.out_exhaust;
    case 59: return fa.out_supply;
    case 60: return pr.sdp_exhaust == PROTO_INVALID_I32 ? 0 : clamp8(pr.sdp_exhaust / 1000); /* Pa */
    case 61: return pr.sdp_supply == PROTO_INVALID_I32 ? 0 : clamp8(pr.sdp_supply / 1000);
    case 92: return pair_hi;
    case 93: return pair_lo;
    default: return 0; /* the original returns its RAM for any address; unknown values read 0 */
    }
}

/* Clock from the remote control: weekday and time, no date. The date is moved to the nearest day with that weekday
 * (the XIAO corrects it from NTP); without a valid RTC a reference week is used. */
static void set_clock(uint8_t wd_bit, uint8_t h, uint8_t m)
{
    uint8_t target = 0;
    while (target < 7 && !(wd_bit & (1u << target)))
        target++;
    if (target >= 7 || h > 23 || m > 59)
        return;
    uint32_t days = rtc_time_valid() ? rtc_now() / 86400u : 20458u; /* 2026-01-05 was a Monday */
    int8_t cur = (int8_t)((days + 3u) % 7u);
    int8_t delta = (int8_t)((target - cur + 7) % 7);
    if (delta > 3)
        delta = (int8_t)(delta - 7);
    days = (uint32_t)((int32_t)days + delta);
    rtc_set(days * 86400u + (uint32_t)h * 3600u + (uint32_t)m * 60u);
}

uint8_t j9_write(uint16_t a, const uint8_t *vals, uint8_t n)
{
    if (a >= P300_PROG_BASE && a + n <= P300_PROG_BASE + P300_PROGRAMS * P300_PROG_SIZE) {
        control_remote_programs((uint8_t)(a - P300_PROG_BASE), vals, n);
        return MB_EX_NONE;
    }
    uint8_t wd, h, m;
    clock_regs(&wd, &h, &m);
    bool clock = false;
    calibration_data *c = calibration();
    uint16_t service = service_left_h();
    bool service_set = false, ref_set = false;
    for (uint8_t k = 0; k < n; k++) {
        uint16_t reg = (uint16_t)(a + k);
        uint8_t v = vals[k];
        switch (reg) {
        case P300_REG_LEVEL:
            if (control_remote_set_level(v) != RES_OK)
                return MB_EX_VALUE;
            break;
        case P300_REG_BASE_FLOW:
            if (cfg_set(CFG_BASE_FLOW, (int32_t)v * 10) != RES_OK)
                return MB_EX_VALUE;
            break;
        case P300_REG_WEEKDAY: wd = v; clock = true; break;
        case P300_REG_HOUR: h = v; clock = true; break;
        case P300_REG_MINUTE: m = v; clock = true; break;
        case P300_REG_COMMAND: control_remote_command(v); break;
        case P300_REG_VARIANT:      /* resets the original: never */
            return MB_EX_VALUE;
        case 92: pair_hi = v; break; /* XDATA 0x78 / 0x79 of the original: address for Reg 47 = 153 */
        case 93: pair_lo = v; break;
        case P300_REG_SERVICE_TEST:
            /* factory test / reset: never, except 153 = store Reg 92/93 as radio address (original 0x12E6), the only
             * way the original has to take an address: presumably how a remote control is assigned (manual p. 25,
             * display "000"). 0x0000 and 0xFFFF are no addresses (original 0x267D). */
            if (v != 153 || (pair_hi == 0 && pair_lo == 0) || (pair_hi == 0xFF && pair_lo == 0xFF) ||
                cfg_set(CFG_RADIO_ADDR, (int32_t)((uint16_t)pair_hi << 8 | pair_lo)) != RES_OK)
                return MB_EX_VALUE;
            break;
        case P300_REG_FIREPLACE:
            if (cfg_set(CFG_FIREPLACE, v) != RES_OK)
                return MB_EX_VALUE;
            break;
        case P300_REG_BYPASS_TMAX: /* limits of the original (20-30 / 10-20 degC) apply */
            if (cfg_set(CFG_BYPASS_TMAX, (int32_t)v * 10) != RES_OK)
                return MB_EX_VALUE;
            break;
        case P300_REG_BYPASS_TMIN:
            if (cfg_set(CFG_BYPASS_TMIN, (int32_t)v * 10) != RES_OK)
                return MB_EX_VALUE;
            break;
        case 40: service = (uint16_t)((service & 0x00FF) | (uint16_t)v << 8); service_set = true; break;
        case 41: service = (uint16_t)((service & 0xFF00) | v); service_set = true; break;
        case P300_REG_STANDBY_H:
            if (cfg_set(CFG_STANDBY_H, v) != RES_OK)
                return MB_EX_VALUE;
            control_remote()->standby_h = v;
            break;
        case P300_REG_REF1: c->ref_exhaust = (uint16_t)v * 14u; ref_set = true; break;
        case P300_REG_REF2: c->ref_supply = (uint16_t)v * 14u; ref_set = true; break;
        default: break; /* original: no handler, no effect */
        }
    }
    if (clock)
        set_clock(wd, h, m);
    if (service_set && service <= SERVICE_INTERVAL_H) {
        uint32_t used = SERVICE_INTERVAL_H - service, now = hours_get();
        c->service_start_h = now > used ? now - used : 0;
        ref_set = true;
    }
    if (ref_set)
        calibration_save();
    return MB_EX_NONE;
}

static int16_t ops_read(void *ctx, uint16_t a)
{
    (void)ctx;
    return j9_read(a);
}

static uint8_t ops_write(void *ctx, uint16_t a, const uint8_t *v, uint8_t n)
{
    (void)ctx;
    return j9_write(a, v, n);
}

static const mb_slave_ops OPS = {0, ops_read, ops_write};

uint16_t j9_slave(const uint8_t *req, uint16_t n, uint8_t *resp, uint16_t max)
{
    j9_refresh();
    return mb_slave_handle(req, n, resp, max, &OPS);
}

void j9_task(uint32_t now)
{
    if (tx_pos < tx_len)
        return; /* still sending the previous answer */
    uint8_t sreg = SREG;
    cli();
    uint16_t n = mb_rx_frame((mb_rx *)&rx, now);
    static uint8_t req[MB_MAX_FRAME];
    if (n)
        memcpy(req, (const void *)rx.buf, n);
    SREG = sreg;
    if (!n)
        return;
    j9_refresh();
    uint16_t len = mb_slave_handle(req, n, tx_buf, sizeof tx_buf, &OPS);
    if (!len)
        return;
    tx_len = len;
    tx_pos = 0;
    USART2.CTRLA |= USART_DREIE_bm; /* the interrupt sends the answer */
}
