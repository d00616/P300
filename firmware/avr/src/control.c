/*
 * Ventilation control: level arbitration, fan speed control, bypass, frost protection, supply air monitoring,
 * calibration, optional pre-heater, fault handling. Behaviour follows the original firmware where it is known
 * (docs/firmware-analyse.md, docs/neue-steuerung.md); deviations are marked "deviation".
 */
#include "control.h"

#include <stdlib.h>
#include <math.h>
#include <string.h>

#include "analog.h"
#include "ramfree.h"
#include "board.h"
#include "co2.h"
#include "demand.h"
#include "co2_baseline.h"
#include "fan.h"
#include "proto.h"
#include "sensors.h"
#include "settings.h"
#include "p300_remote.h"
#include "signal.h"
#include "systick.h"

#define STEP_MS 250u
#define RAMP_RPM_PER_STEP 30   /* deviation: every setpoint change is ramped (120 rpm/s). The original ramps in 30 rpm
                                * steps only in its frost cycle (0x318C) and copies the target otherwise (0x0306) */
#define MIN_RUN_RPM 600
#define FAN_FAIL_OUTPUT 60     /* output at which a standing fan counts as failure */
#define FAN_FAIL_RPM 200
#define FAN_FAIL_S 20
#define FAN_RETRY_MIN 10
#define FAN_RETRIES 3
#define TEMP_FAIL_S 5
#define J7_PRESENT_MV 500      /* sensor board outputs >= 1 V at 0 Pa (1-5 V characteristic) */
/* J7 zero point: measured while both fans stand (output 0, tacho 0) for J7_ZERO_STILL_S. The original reads 0 about
 * 20 s after switching the fans off, i.e. a few seconds after they stopped (capture 03.12.2026, notes
 * firmware-analyse.md). Kept in RAM only: the offset drifts with the temperature of the sensor board. */
#define J7_ZERO_MV 1000        /* nominal zero (forum thread 477458) until measured */
#define J7_ZERO_MIN_MV 850     /* plausible zero window; outside it the nominal value stays */
#define J7_ZERO_MAX_MV 1150
#define J7_ZERO_STILL_S 10
#define J7_ZERO_BOOT_MAX_S 30  /* power-up: fans held at 0 at most this long for the first zero point */
#define BYPASS_DEADTIME_MS 200 /* between switching K3 and K2 */
#define BYPASS_MIN_DWELL_MIN 10 /* deviation: no move earlier than this after the previous one (auto mode) */
#define SUPPLY_COLD_DEBOUNCE_S 30
#define SUPPLY_COLD_TEST_S 120 /* original: 2 min test interval */
#define MANUAL_TIMEOUT_MIN 10
/* fan test only with the housing open: there the fans build up next to no pressure across the exchanger. Closed
 * housing at level 1 reads about 13 counts of the original (~14 Pa, notes modbus-register.md). */
#define MANUAL_DP_MAX_MPA 8000
#define MANUAL_DP_S 2
#define HEATER_POSTRUN_S 120 /* own addition */
#define FROST_STOP_MIN 240 /* fireplace setting: off instead of the frost cycle (original XDATA 0x00FF) */
#define HEATER_STEP_S 255   /* original: counter 0x0169 = 0xFF, 1 s RTC interrupt */

/* ------------------------------------------------------------------------------------------------ state */

static uint8_t state = STATE_STARTUP;
static uint32_t faults;
static uint32_t step_ms;     /* time of the last control step */
static uint32_t boot_ms;

/* level */
static uint8_t level = 2, level_src = LEVEL_SRC_REMOTE;
static bool req_active;
static uint8_t req_level;
static uint32_t req_until_ms; /* 0 = unlimited */
static bool link_up;
static uint32_t link_ms;
/* automatic functions (CTRL_F_*): flow above / instead of the flow of the level */
static uint8_t ctrl_off;          /* CMD_CTRL_DISABLE, cleared on link loss */
static uint8_t ctrl_active;
static uint16_t xf_flow;          /* CMD_REQUEST_FLOW, 0 = none */
static uint32_t xf_until_ms;      /* 0 = unlimited */
static uint16_t auto_flow;        /* 0 = flow of the level */
static uint16_t xs_flow = 0xFFFF; /* CMD_SET_FLOW: exact flow from the XIAO, 0xFFFF = none, 0 = fans off */
static uint32_t xs_until_ms;
static uint32_t ramp_ms;
static uint16_t pa_cap;  /* flow limit from CFG_DEMAND_PA_MAX, 0 = none */
static uint32_t pa_ms;

/* temperatures */
static int16_t temp[4];
static uint16_t temp_bad_steps[4];

/* fans */
typedef struct {
    uint16_t target;   /* rpm wanted by the logic */
    uint16_t set;      /* ramped setpoint */
    float integ;
    uint16_t fail_steps;
} fan_ctl;
static fan_ctl fans[2];
static uint16_t flow_sup;
static uint8_t fan_retries;
static uint32_t fan_retry_ms;
static bool manual;
static uint8_t manual_out[2];
static uint32_t manual_until;
static uint8_t manual_dp_steps;

/* bypass */
static uint8_t bp_state = BYPASS_UNKNOWN, bp_mode = BYPASS_MODE_AUTO;
static uint8_t bp_phase;       /* 0 idle, 1 direction set (dead time), 2 running, 3 stopping (dead time) */
static uint8_t bp_goal;        /* BYPASS_OPEN / BYPASS_CLOSED */
static uint32_t bp_t;          /* phase timer */
static uint32_t bp_last_move_ms;

/* frost / supply cold */
static uint16_t frost_steps;
static uint8_t frost_phase;    /* 0 none, 1 throttling, 2 recovering */
static uint16_t frost_limit;   /* supply rpm limit during the cycle */
static uint16_t cold_steps;
static uint32_t cold_until_ms;
static uint32_t cold_test_until_ms;
static uint32_t frost_stop_until_ms; /* fireplace setting: end of the 4 h off */
#if P300_KINDLE /* optional, not in the released builds (protocol.h) */
static uint32_t kindle_until_ms;     /* kindling aid (CMD_KINDLE), 0 = off */
static bool kindle_on(uint32_t now)
{
    if (kindle_until_ms && time_reached(now, kindle_until_ms))
        kindle_until_ms = 0;
    return kindle_until_ms != 0;
}
uint8_t control_kindle(bool on)
{
    kindle_until_ms = on ? (millis() + (uint32_t)cfg(CFG_KINDLE_MIN) * 60000ul) | 1u : 0;
    return RES_OK;
}
#else
static inline bool kindle_on(uint32_t now) { (void)now; return false; }
uint8_t control_kindle(bool on) { (void)on; return RES_UNKNOWN_CMD; }
#endif

/* pressure */
static uint8_t psrc = PSRC_NONE;
static bool psrc_seen;
static int32_t dp[2];          /* mPa, per fan side */

/* calibration */
enum { CS_IDLE, CS_BYPASS, CS_PRERUN, CS_REST, CS_POINT, CS_REGULATE };
static uint8_t cal_step = CS_IDLE, cal_kind, cal_point;
static uint32_t cal_t, cal_start_ms, cal_cycle_ms;
static uint16_t cal_rpm[2];
static uint8_t cal_ok_count, cal_sat_count;
static bool filter_changed;
static uint8_t weekly_last_day = 0xFF;
static uint32_t weekly_uptime_next_ms;

/* heater */
static bool heater_on;     /* step counter above 0: minimum supply speed */
static bool heater_relay;  /* K4, J3 pin 1/4 (original P2.2) */
static uint8_t heater_n;   /* step counter 0-10 (original XDATA 0x5E) */
static uint32_t heater_step_ms;
static float heater_mv;
static uint32_t heater_postrun_until;

/* J15 IO */
static uint8_t io_mode = IO_INPUT_PULLUP;

/* ------------------------------------------------------------------------------------------------ faults */

static void send_event(uint8_t code, int32_t arg)
{
    msg_event e = {code, arg};
    proto_send(MSG_EVENT, &e, sizeof e);
}

void fault_set(uint8_t code, bool active)
{
    uint32_t bit = FAULT_BIT(code);
    if (active == !!(faults & bit))
        return;
    if (active) {
        faults |= bit;
        send_event(EV_FAULT_SET, code);
        if (!(bit & FAULT_WARNINGS))
            signal_beep_code(code);
    } else {
        faults &= ~bit;
        send_event(EV_FAULT_CLEARED, code);
    }
}

uint32_t control_faults(void) { return faults; }
uint8_t control_state(void) { return state; }
static uint16_t flow_ex;
/* frost cycle: supply throttled, flow not constant */
static bool remote_sos(void);
static bool vent_normal(void) { return state == STATE_NORMAL && !manual && !remote_sos(); }
uint8_t control_vent_class(void)
{
    if (!vent_normal() || !flow_ex)
        return 0;
    return (uint8_t)(flow_ex / 2u > 254u ? 254u : flow_ex / 2u < 1u ? 1u : flow_ex / 2u);
}
uint16_t control_flow_exhaust(void) { return vent_normal() ? flow_ex : 0; }
uint8_t control_funcs(void) { return (uint8_t)(cfg(CFG_CTRL_FUNCS) & ~ctrl_off); }

/* ------------------------------------------------------------------------------------------------ helpers */

static bool t_ok(uint8_t i) { return temp[i] != PROTO_INVALID_I16; }
int16_t control_temp_c100(uint8_t i) { return i < 4 ? temp[i] : PROTO_INVALID_I16; }
static int16_t c10_to_c100(int32_t c10) { return (int16_t)(c10 * 10); }

static uint16_t clamp_u16(int32_t v, int32_t lo, int32_t hi)
{
    return (uint16_t)(v < lo ? lo : v > hi ? hi : v);
}

static const uint16_t QREF[2][2] = {{200, 160}, {300, 230}}; /* [variant][point], m3/h (0x27EC) */

uint16_t level_flow(uint8_t lv)
{
    int32_t base = cfg(CFG_BASE_FLOW);
    switch (lv) {
    case 1: return (uint16_t)(base * cfg(CFG_LEVEL1_PCT) / 100);
    case 2: return (uint16_t)base;
    case 3: return (uint16_t)(base * cfg(CFG_LEVEL3_PCT) / 100);
    default: return 0;
    }
}

/* rpm for a flow on one side: from the calibration (n = Q * n_cal / Q_ref, original 0x2B1A) or the fallback */
static uint16_t flow_to_rpm(uint8_t fan, uint16_t flow)
{
    if (!flow)
        return 0;
    calibration_data *c = calibration();
    int32_t rpm;
    if (c->status == CAL_OK) {
        uint16_t n_cal = fan == FAN_EXHAUST ? c->rpm_exhaust : c->rpm_supply;
        rpm = (int32_t)flow * n_cal / QREF[cfg(CFG_VARIANT)][c->point & 1];
    } else {
        int32_t n2 = cfg(fan == FAN_EXHAUST ? CFG_FALLBACK_RPM_EXHAUST : CFG_FALLBACK_RPM_SUPPLY);
        int32_t q2 = fan == FAN_EXHAUST ? cfg(CFG_BASE_FLOW) : cfg(CFG_BASE_FLOW) * cfg(CFG_SUPPLY_RATIO_PCT) / 100;
        rpm = n2 * flow / (q2 ? q2 : 1);
    }
    return clamp_u16(rpm, MIN_RUN_RPM, cfg(CFG_FAN_MAX_RPM));
}

/* ------------------------------------------------------------------------------------------------ inputs */

static void update_temperatures(void)
{
    if (!analog_ready())
        return;
    bool bad = false;
    for (uint8_t i = 0; i < 4; i++) {
        int16_t t = ntc_ratio_to_c100(analog_ratio(ADC_CH_T1 + i));
        if (t == PROTO_INVALID_I16) {
            if (temp_bad_steps[i] < 0xFFFF)
                temp_bad_steps[i]++;
            if (temp_bad_steps[i] >= TEMP_FAIL_S * (1000 / STEP_MS)) {
                /* NTC failed: the SHT45 at the same place (CFG_SENSOR_MAP) stands in, the fault stays (10.12.2026) */
                int16_t s;
                temp[i] = sht45_at_place((uint8_t)(i + 1), &s, NULL) ? s : PROTO_INVALID_I16;
                bad = true;
            }
        } else {
            temp_bad_steps[i] = 0;
            temp[i] = t;
        }
    }
    fault_set(FAULT_TEMP_SENSOR, bad);
}

static uint16_t board_mv(uint8_t ch, uint8_t num, uint8_t den)
{
    return (uint16_t)((uint32_t)analog_pin_mv(ch) * num / den);
}

/*
 * J8 (user 12.12.2026), compatible with the original (connection diagram, see docs: pin 2 / pin 4 to +12 V = level 1 /
 * level 3 for a 3-step switch or hygrostat, pin 7 0-10 V external level: 3 V level 1, 6 V level 2, 9 V level 3).
 * Pin 7 sets the flow without steps through these points (between them linear, below 3 V level 1, above 9 V level 3),
 * like the Home Assistant flow; below 1.5 V it requests nothing. Pins 2 and 4 can be 0-10 V sensors for the demand mode
 * instead (CFG_J8_AQ_MODE / CFG_J8_RH_MODE). Inputs: divider 33k/10k, filtered over about 2 s (8 steps of 250 ms).
 */
#define J8_CONTACT_ON_MV 6000
#define J8_CONTACT_OFF_MV 4000
#define J8_VOL_ON_MV 1500
#define J8_VOL_OFF_MV 1200
#define J8_SENSOR_MIN_MV 100 /* below: no sensor connected */
static uint16_t j8_mv[3];    /* filtered pin 2, 4, 7 */
static bool j8_have, j8_c_aq, j8_c_rh, j8_v_on;

static void update_j8(void)
{
    if (!analog_ready())
        return;
    static const uint8_t ch[3] = {ADC_CH_AQ, ADC_CH_RH, ADC_CH_VOL};
    for (uint8_t i = 0; i < 3; i++) {
        uint16_t v = board_mv(ch[i], DIV_J8_NUM, DIV_J8_DEN);
        j8_mv[i] = j8_have ? (uint16_t)(((uint32_t)j8_mv[i] * 7u + v) / 8u) : v;
    }
    j8_have = true;
    j8_c_aq = cfg(CFG_J8_AQ_MODE) == J8_MODE_CONTACT && j8_mv[0] > (j8_c_aq ? J8_CONTACT_OFF_MV : J8_CONTACT_ON_MV);
    j8_c_rh = cfg(CFG_J8_RH_MODE) == J8_MODE_CONTACT && j8_mv[1] > (j8_c_rh ? J8_CONTACT_OFF_MV : J8_CONTACT_ON_MV);
    j8_v_on = j8_mv[2] > (j8_v_on ? J8_VOL_OFF_MV : J8_VOL_ON_MV);
}

/* level of the J8 contacts, 0 = none (pin 4 / level 3 wins if both are closed) */
static uint8_t j8_contact_level(void) { return j8_c_rh ? 3 : j8_c_aq ? 1 : 0; }

/* flow requested on pin 7, 0xFFFF = none; in steps of 5 m3/h so a slowly drifting voltage does not move the fans */
static uint16_t j8_flow(void)
{
    if (!j8_v_on)
        return 0xFFFF;
    uint16_t mv = j8_mv[2] < 3000 ? 3000 : j8_mv[2] > 9000 ? 9000 : j8_mv[2];
    uint8_t seg = mv >= 6000 ? 1 : 0;
    int32_t a = level_flow((uint8_t)(1 + seg)), b = level_flow((uint8_t)(2 + seg));
    int32_t f = a + (b - a) * (int32_t)(mv - 3000u - 3000u * seg) / 3000;
    return (uint16_t)((f + 2) / 5 * 5);
}

uint16_t control_j8_co2_ppm(void)
{
    if (!j8_have || cfg(CFG_J8_AQ_MODE) != J8_MODE_SENSOR || j8_mv[0] < J8_SENSOR_MIN_MV)
        return 0;
    return (uint16_t)((uint32_t)j8_mv[0] * (uint32_t)cfg(CFG_J8_AQ_FULL) / 10000u);
}

bool control_j8_rh_c100(uint16_t *rh_c100)
{
    if (!j8_have || cfg(CFG_J8_RH_MODE) != J8_MODE_SENSOR || j8_mv[1] < J8_SENSOR_MIN_MV)
        return false;
    uint32_t v = (uint32_t)j8_mv[1] * (uint32_t)cfg(CFG_J8_RH_FULL) / 100u; /* 0.01 % */
    *rh_c100 = (uint16_t)(v > 10000u ? 10000u : v);
    return true;
}

bool control_j7_present(void)
{
    return analog_ready() && board_mv(ADC_CH_P1, DIV_J7_NUM, DIV_J7_DEN) > J7_PRESENT_MV &&
           board_mv(ADC_CH_P2, DIV_J7_NUM, DIV_J7_DEN) > J7_PRESENT_MV;
}

static uint16_t j7_zero[2] = {J7_ZERO_MV, J7_ZERO_MV};
static uint8_t j7_zero_valid; /* bit 0 sensor 1, bit 1 sensor 2: measured since power-up */
static uint16_t still_steps;  /* both fans stopped (output 0, tacho 0) for this many steps */

static uint8_t j7_index(uint8_t ch) { return ch == ADC_CH_P1 ? 0 : 1; }

static int32_t j7_mpa(uint8_t ch)
{
    /* U = 0.0273 V/Pa * dp + U0 (SDP1000 board, forum thread 477458; U0 nominal 1.0 V, measured at standstill)
     * -> 36.63 mPa per mV */
    int32_t mv = board_mv(ch, DIV_J7_NUM, DIV_J7_DEN);
    return (mv - (int32_t)j7_zero[j7_index(ch)]) * 36630L / 1000L;
}

/* zero point of the J7 board while the fans stand (power-up, off, calibration rest, frost or cold stop) */
static void j7_zero_track(void)
{
    bool still = fan_get_output(FAN_EXHAUST) == 0 && fan_get_output(FAN_SUPPLY) == 0 && fan_rpm(FAN_EXHAUST) == 0 &&
                 fan_rpm(FAN_SUPPLY) == 0;
    if (!still) {
        still_steps = 0;
        return;
    }
    if (still_steps < 0xFFFFu)
        still_steps++;
    if (still_steps < J7_ZERO_STILL_S * (1000 / STEP_MS) || !control_j7_present())
        return;
    static const uint8_t CH[2] = {ADC_CH_P1, ADC_CH_P2};
    for (uint8_t i = 0; i < 2; i++) {
        uint16_t mv = board_mv(CH[i], DIV_J7_NUM, DIV_J7_DEN);
        if (mv < J7_ZERO_MIN_MV || mv > J7_ZERO_MAX_MV)
            continue;
        uint8_t bit = (uint8_t)(1u << i);
        /* first value directly, then a slow average against ADC noise */
        j7_zero[i] = (j7_zero_valid & bit) ? (uint16_t)(((uint32_t)j7_zero[i] * 7u + mv + 4u) / 8u) : mv;
        j7_zero_valid |= bit;
    }
}

static void update_pressure(void)
{
    int32_t src = cfg(CFG_PRESSURE_SOURCE);
    bool sdp_ok = sdp_present(0) && sdp_present(1);
    bool j7_ok = control_j7_present();
    uint8_t s = PSRC_NONE;
    if ((src == 0 || src == 1) && sdp_ok)
        s = PSRC_SDP810;
    else if ((src == 0 || src == 2) && j7_ok)
        s = PSRC_J7;
    psrc = s;
    if (s != PSRC_NONE)
        psrc_seen = true;
    fault_set(FAULT_PRESSURE_SENSOR, psrc_seen && s == PSRC_NONE && src != 3);

    if (s == PSRC_SDP810) {
        int32_t inv = cfg(CFG_SDP_INVERT);
        dp[0] = sdp_mpa(0);
        dp[1] = sdp_mpa(1);
        if ((inv & 1) && dp[0] != PROTO_INVALID_I32)
            dp[0] = -dp[0];
        if ((inv & 2) && dp[1] != PROTO_INVALID_I32)
            dp[1] = -dp[1];
    } else if (s == PSRC_J7) {
        dp[0] = j7_mpa(ADC_CH_P1); /* sensor 1: extract -> exhaust */
        dp[1] = j7_mpa(ADC_CH_P2); /* sensor 2: outdoor -> supply */
    } else {
        dp[0] = dp[1] = PROTO_INVALID_I32;
    }
}

/* ------------------------------------------------------------------------------------------------ level */

/* Behaviour towards the remote control like the original mainboard (lib/p300_remote.c): level incl. 1F and
 * standby, Reg 7 commands, 20 timer programs. Driven once per minute with the RTC time. */
static p300_remote remote;
static uint8_t bp_lv = 2; /* level 1-3 whose profile gives the humidity limits of the bypass */
static uint32_t remote_key = 0xFFFFFFFFu;

static uint32_t minutes(uint32_t now_ms) { return now_ms / 60000u; }
static int16_t t1_c10(void) { return t_ok(0) ? (int16_t)(temp[0] / 10) : (int16_t)-32768; }

static void remote_tick(uint32_t now)
{
    bool tv = rtc_time_valid();
    uint32_t t = tv ? rtc_now() : 0;
    uint32_t key = tv ? t / 60u : minutes(now);
    if (key == remote_key)
        return;
    remote_key = key;
    remote.standby_h = (uint8_t)cfg(CFG_STANDBY_H);
    uint8_t day_bit = 0, h = 0, m = 0; /* day_bit 0: no program starts or ends (no valid time / disabled) */
    if (tv && cfg(CFG_SCHEDULE_ENABLED)) {
        uint32_t days = t / 86400u;
        day_bit = (uint8_t)(1u << ((days + 3u) % 7u)); /* 1970-01-01 was a Thursday; Monday = bit 0 */
        h = (uint8_t)((t % 86400u) / 3600u);
        m = (uint8_t)((t % 3600u) / 60u);
    }
    /* after power-up: a program that should run now starts at once (user 10.12.2026); only in the first 10 min, so
     * a clock that comes late (XIAO time) does not override a level set by hand in the meantime */
    static bool resumed;
    if (!resumed && day_bit) {
        resumed = true;
        if (now < 600000ul && p300_remote_resume(&remote, day_bit, h, m, minutes(now)))
            send_event(EV_PROGRAM_RESUMED, remote.program);
    }
    remote.ext_source = req_active || (remote.level != 0 && (j8_contact_level() || j8_flow() != 0xFFFF));
    p300_remote_minute(&remote, day_bit, h, m, t1_c10(), minutes(now));
}

p300_remote *control_remote(void) { return &remote; }
static bool remote_sos(void) { return remote.sos; }

uint8_t control_remote_set_level(uint8_t lv)
{
    if (!p300_remote_set_level(&remote, lv, minutes(millis())))
        return RES_BAD_VALUE;
    req_active = false; /* a level set at the remote control (or like it) ends a XIAO request: the last command wins */
    return RES_OK;
}

void control_remote_command(uint8_t cmd)
{
    if (p300_remote_command(&remote, cmd, t1_c10()))
        control_start_calibration(CAL_KIND_INITIAL); /* original: Reg 7 = 1 requests a (new) initial calibration */
}

void control_remote_programs(uint8_t offset, const uint8_t *vals, uint8_t n)
{
    p300_remote_write_programs(&remote, offset, vals, n, minutes(millis()));
    memcpy(programs(), remote.programs, sizeof remote.programs);
    schedule_save(); /* EEPROM: only changed bytes are written */
}


/*
 * Automatic flow. Fixed mode: the flow of the level; the minimum flow of the XIAO (CMD_REQUEST_FLOW) can raise it.
 * Demand mode (CFG_DEMAND, 10.12.2026, replaces the day/night CO2 functions of 17.11.2026): level 1-3 run their
 * profile (demand.c); 1F and off keep the logic of the original. Changes ramp (co2_ramp, per minute). Returns the
 * wanted exhaust flow, 0 = flow of the level.
 */
static uint16_t automatic(uint32_t now, uint8_t lv, uint8_t *src)
{
    ctrl_active = 0;
    if (co2_frc_active()) { /* maintenance calibration: the chosen level, no automatic (10.12.2026: level 3 made the
                             * SCD41 in the supply air jump by 80 ppm per minute, the photoacoustic cell is disturbed
                             * by the air stream; with 1F or off the reading stays steady) */
        demand_idle();
        return 0;
    }
    if (!lv) {
        demand_idle();
        return 0;
    }
    bp_lv = lv;
    uint16_t base = level_flow(lv), want = base;
    bool f1 = !req_active && remote.level == P300_LEVEL_1F;
    if (cfg(CFG_DEMAND) && !f1) {
        const uint16_t lf[3] = {level_flow(1), level_flow(2), level_flow(3)};
        bool running = fan_rpm(FAN_EXHAUST) > 300 && fan_rpm(FAN_SUPPLY) > 300;
        want = demand_flow(now, lv, lf, running);
        *src = LEVEL_SRC_DEMAND;
    } else {
        demand_idle();
    }
    uint16_t xf = xf_flow, dmax = level_flow(3);
    if (xf > want && dmax > want) {
        want = xf < dmax ? xf : dmax;
        *src = LEVEL_SRC_XIAO_FLOW;
    }
    if (want == base && !auto_flow)
        return 0;
    return want;
}

/* exact flow from the XIAO (CMD_SET_FLOW): reported as the nearest level 1-3 */
static uint8_t flow_level(uint16_t f)
{
    if (!f)
        return 0;
    if (f <= (level_flow(1) + level_flow(2)) / 2u)
        return 1;
    return f <= (level_flow(2) + level_flow(3)) / 2u ? 2 : 3;
}

static void update_level(uint32_t now)
{
    int32_t timeout_s = cfg(CFG_LINK_TIMEOUT_S);
    /* signed: link_ms is set by proto_poll() with millis(), after now was taken (same loop) */
    if (link_up && timeout_s && (int32_t)(now - link_ms) > (int32_t)timeout_s * 1000) {
        link_up = false;
        fault_set(FAULT_LINK, true);
        if (req_active) {
            req_active = false;
            req_until_ms = 0;
        }
        ctrl_off = 0; /* the AVR runs all its functions again */
        xf_flow = 0;
        xs_flow = 0xFFFF; /* Home Assistant control ends: the AVR runs alone */
        demand_link_lost();
    }
    if (req_active && req_until_ms && time_reached(now, req_until_ms))
        req_active = false;
    if (xf_flow && xf_until_ms && time_reached(now, xf_until_ms))
        xf_flow = 0;
    if (xs_flow != 0xFFFF && xs_until_ms && time_reached(now, xs_until_ms))
        xs_flow = 0xFFFF;

    /* Priority of the J8 inputs as the original implements it (code 0x1994-0x1A92, analysis 13.12.2026): off >
     * pin 4 (level 3) > pin 7 (0-10 V) > pin 2 (level 1) > 1F > timer program > level by hand. The manual (BIA 2015
     * p. 21) ranks 1F and the program above 0-10 V and pin 2; the code of the original does not. */
    update_j8();
    uint8_t lv, src;
    bool j8_ok = remote.level != 0; /* "off" chosen on the remote control wins over J8 */
    uint16_t want, jf = j8_ok && j8_contact_level() != 3 ? j8_flow() : 0xFFFF;
    if (req_active) {
        lv = req_level;
        src = LEVEL_SRC_XIAO;
        jf = 0xFFFF;
    } else if (j8_ok && (j8_contact_level() == 3 || (jf == 0xFFFF && j8_contact_level() == 1))) {
        lv = j8_contact_level(); /* J8 pin 4 / pin 2 closed: level 3 / level 1 as the original */
        src = LEVEL_SRC_J8;
    } else {
        lv = p300_remote_fan_level(&remote, minutes(now)); /* standby and the off phase of 1F give 0 */
        src = remote.program >= 0 ? LEVEL_SRC_PROGRAM : LEVEL_SRC_REMOTE;
    }
    if (kindle_on(now) && lv < 2) /* kindling aid: supply at least level 2, extract off (update_fan_targets) */
        lv = 2;
    uint8_t asrc = src;
    if (xs_flow != 0xFFFF && !co2_frc_active()) { /* the XIAO sets the flow (Home Assistant), protection stays */
        lv = flow_level(xs_flow);
        want = xs_flow;
        asrc = LEVEL_SRC_XIAO_FLOW;
        demand_idle();
        ctrl_active = 0;
    } else if (jf != 0xFFFF && !co2_frc_active()) { /* J8 pin 7: like the Home Assistant flow, below it in priority */
        lv = flow_level(jf);
        want = jf;
        asrc = LEVEL_SRC_J8;
        demand_idle();
        ctrl_active = 0;
    } else {
        want = automatic(now, lv, &asrc);
    }
    /* pressure limit (demand mode on level 1/2 only): dp grows with the square of the flow, so the flow at the limit
     * is flow * sqrt(limit / dp); lowered at once, raised again by 5 m3/h per minute below 90 % of the limit.
     * Level 3, the Home Assistant flow and J8 0-10 V run without it, as the original has no limit (user 26.12.2026:
     * 50 Pa is the upper calibration point, above it the flow is extrapolated; wanted more air passes it). */
    bool free_flow = asrc == LEVEL_SRC_DEMAND && lv != 3;
    int32_t pmax = cfg(CFG_DEMAND_PA_MAX) * 100; /* mPa */
    /* The cap comes from the flow the fans run now (measured rpm), not from flow_ex alone: flow_ex is the setpoint,
     * already lowered by the cap, while dp follows only as the fans slow down. With flow_ex every 250 ms step multiplied
     * the cap again and the flow collapsed within seconds (26.12.2026: 230 -> 16 m3/h after a CO2 target jump). */
    int32_t dpm = 0;
    uint16_t c = 0xFFFF;
    for (uint8_t i = 0; i < 2; i++) {
        if (dp[i] == PROTO_INVALID_I32)
            continue;
        int32_t a = labs(dp[i]);
        if (a > dpm)
            dpm = a;
        uint16_t set = flow_to_rpm(i, i == FAN_EXHAUST ? flow_ex : flow_sup), rpm = fan_rpm(i);
        if (pmax && a > pmax && set && rpm > 300) {
            uint16_t ci = (uint16_t)((float)flow_ex * rpm / set * sqrtf((float)pmax / (float)a));
            if (ci < c)
                c = ci;
        }
    }
    if (!free_flow || !pmax || !dpm || !flow_ex) {
        pa_cap = 0;
    } else if (dpm > pmax) {
        if (c != 0xFFFF && (!pa_cap || c < pa_cap))
            pa_cap = c;
        pa_ms = now;
    } else if (pa_cap && dpm < pmax * 9 / 10 && (uint32_t)(now - pa_ms) >= 60000u) {
        pa_ms = now;
        pa_cap = pa_cap + 5u >= 400u ? 0 : (uint16_t)(pa_cap + 5u);
    }
    if (pa_cap && want > pa_cap)
        want = pa_cap;
    demand_pa_limited(pa_cap != 0 && want == pa_cap);

    if (co2_frc_active()) {
        auto_flow = want; /* at once */
    } else if (lv != level || asrc == LEVEL_SRC_XIAO_FLOW || (asrc == LEVEL_SRC_J8 && jf != 0xFFFF) ||
               (asrc == LEVEL_SRC_DEMAND && demand_restarted())) {
        /* a new level and the Home Assistant flow apply at once (10.12.2026: 1F took 4 min through the minute ramp);
         * the rpm ramp of the fans keeps it smooth */
        auto_flow = want == level_flow(lv) ? 0 : want;
        ramp_ms = now;
    } else if (!want) {
        auto_flow = 0;
    } else {
        if (!auto_flow) { /* start from the flow running now */
            auto_flow = flow_ex ? flow_ex : level_flow(lv);
            ramp_ms = now - 60000u;
        }
        if ((uint32_t)(now - ramp_ms) >= 60000u) {
            ramp_ms = now;
            if (asrc == LEVEL_SRC_DEMAND) { /* ramp of the control curve */
                uint8_t up = demand_ramp_up(), dn = demand_ramp_down();
                auto_flow = want > auto_flow ? (want - auto_flow > up ? (uint16_t)(auto_flow + up) : want)
                                             : (auto_flow - want > dn ? (uint16_t)(auto_flow - dn) : want);
            } else {
                auto_flow = co2_ramp(auto_flow, want);
            }
        }
        if (auto_flow == level_flow(lv) && want == auto_flow)
            auto_flow = 0; /* back at the flow of the level */
    }
    if (auto_flow)
        src = asrc;
    if (co2_corrected())
        ctrl_active |= CTRL_F_BASELINE;
    if (src != level_src && level_src == LEVEL_SRC_XIAO)
        send_event(EV_REQUEST_EXPIRED, lv);
    level = lv;
    level_src = src;
}

uint8_t control_ctrl_disable(uint8_t mask)
{
    if (mask & (uint8_t)~CTRL_F_ALL)
        return RES_BAD_VALUE;
    ctrl_off = mask;
    return RES_OK;
}

uint8_t control_request_flow(uint16_t flow, uint16_t duration_min)
{
    if (flow > 400)
        return RES_BAD_VALUE;
    xf_flow = flow;
    xf_until_ms = flow && duration_min ? millis() + (uint32_t)duration_min * 60000u : 0;
    if (flow && duration_min && !xf_until_ms)
        xf_until_ms = 1;
    return RES_OK;
}

uint8_t control_set_flow(uint16_t flow, uint16_t duration_min)
{
    if (flow != 0xFFFF && flow > 400)
        return RES_BAD_VALUE;
    xs_flow = flow;
    xs_until_ms = flow != 0xFFFF && duration_min ? millis() + (uint32_t)duration_min * 60000u : 0;
    if (flow != 0xFFFF && duration_min && !xs_until_ms)
        xs_until_ms = 1;
    return RES_OK;
}

void control_link_seen(uint32_t now)
{
    link_ms = now;
    link_up = true;
    fault_set(FAULT_LINK, false);
}

uint8_t control_request_level(uint8_t lv, uint16_t duration_min)
{
    if (lv > 3)
        return RES_BAD_VALUE;
    req_active = true;
    req_level = lv;
    req_until_ms = duration_min ? millis() + (uint32_t)duration_min * 60000u : 0;
    if (duration_min && !req_until_ms)
        req_until_ms = 1;
    return RES_OK;
}

void control_clear_request(void) { req_active = false; }

/* ------------------------------------------------------------------------------------------------ bypass */

static void bypass_drive(uint32_t now)
{
    switch (bp_phase) {
    case 1: /* direction relay set, wait before power */
        if ((uint32_t)(now - bp_t) >= BYPASS_DEADTIME_MS) {
            drv_set(DRV_K2_bm, true);
            bp_phase = 2;
            bp_t = now;
        }
        break;
    case 2:
        if ((uint32_t)(now - bp_t) >= (uint32_t)cfg(CFG_BYPASS_RUNTIME_S) * 1000u) {
            drv_set(DRV_K2_bm, false);
            bp_phase = 3;
            bp_t = now;
        }
        break;
    case 3:
        if ((uint32_t)(now - bp_t) >= BYPASS_DEADTIME_MS) {
            drv_set(DRV_K3_bm, false); /* direction relay back to rest (winter) */
            bp_phase = 0;
            bp_state = bp_goal;
            bp_last_move_ms = now;
            send_event(EV_BYPASS_DONE, bp_state);
        }
        break;
    default:
        break;
    }
}

static void bypass_start(uint8_t goal, uint32_t now)
{
    /* K2 is off whenever K3 changes. Actuator in open/close wiring (measured 05.12.2026 with the original board):
     * brown alone = open, brown + white = close. K2 switches L to brown (J2 pin 3) and K3 COM, K3 released (NC) adds
     * white. Board V4 has brown on K3 NO instead: needs the bridge K3 pad 11-14 (hardware/README.md, known issues). */
    drv_set(DRV_K2_bm, false);
    drv_set(DRV_K3_bm, goal == BYPASS_OPEN);
    bp_goal = goal;
    bp_state = goal == BYPASS_OPEN ? BYPASS_OPENING : BYPASS_CLOSING;
    bp_phase = 1;
    bp_t = now;
}

/* Dew point (own addition 10.12.2026): with an SHT45 at the outdoor (T1) and the extract air (T3) the bypass opens
 * only if the outdoor dew point is not above the indoor one + CFG_BYPASS_DEW_MARGIN (0.5 K hysteresis while open):
 * no humid air in on a sultry evening. Without both sensors the rules of the original alone. Magnus formula
 * (Sonntag 1990: a 17.62, b 243.12 degC). */
static float dew_c(int16_t t_c100, uint16_t rh_c100)
{
    float t = t_c100 / 100.0f, rh = rh_c100 < 100 ? 1.0f : rh_c100 / 100.0f;
    float g = logf(rh / 100.0f) + 17.62f * t / (243.12f + t);
    return 243.12f * g / (17.62f - g);
}

static int16_t bp_dew_out = PROTO_INVALID_I16, bp_dew_in = PROTO_INVALID_I16; /* 0.1 degC, for MSG_STATUS / debug */

/* Humidity rules of the bypass (user 10.12.2026), with an SHT45 outdoors (T1) and in the extract air (T3) and the
 * check on. -1: not known (check off or sensors missing: limits of the original), 0: stay closed, 1: may open.
 *  - Condensation: the air through the open bypass reaches the rooms at about T1; it must stay 1 K above the dew
 *    point of the indoor air (cold ducts and surfaces would get wet).
 *  - Water let in: a sensible exchanger (original) passes the outdoor water vapour anyway, open or closed: no rule
 *    (the flow control of the demand mode handles the humidity). An enthalpy exchanger returns part of the water to
 *    the side it came from, so opening the bypass lets in more outdoor water when the outdoor air is wetter and less
 *    when it is drier: with the outdoor dew point above the indoor one + margin only if the rooms are too dry (below
 *    humidity min of the profile); with drier outdoor air not if the rooms are too dry. */
static int8_t bypass_dew(void)
{
    int16_t to, ti;
    uint16_t ro, ri;
    if (!cfg(CFG_BYPASS_DEW) || !sht45_at_place(SMAP_LOC_OUTDOOR, &to, &ro) || !sht45_at_place(SMAP_LOC_EXTRACT, &ti, &ri)) {
        bp_dew_out = bp_dew_in = PROTO_INVALID_I16;
        return -1;
    }
    float o = dew_c(to, ro), i = dew_c(ti, ri);
    bp_dew_out = (int16_t)(o * 10.0f);
    bp_dew_in = (int16_t)(i * 10.0f);
    float hyst = bp_state == BYPASS_OPEN ? 0.5f : 0.0f;
    if (to / 100.0f < i + 1.0f - hyst)
        return 0; /* condensation */
    if (!cfg(CFG_HX_TYPE))
        return 1;
    int32_t rhmin = cfg(CFG_PROF(bp_lv, PROF_RH_MIN)) * 100;
    bool dry = rhmin && ri < rhmin;
    float margin = cfg(CFG_BYPASS_DEW_MARGIN) / 10.0f + hyst;
    if (o > i + margin)
        return dry ? 1 : 0; /* wetter outdoors: only to humidify too dry rooms */
    if (o < i - 0.5f && dry)
        return 0;           /* drier outdoors would dry the rooms further */
    return 1;
}

static void update_bypass(uint32_t now)
{
    if (bp_phase) {
        bypass_drive(now);
        return;
    }
    if (!cfg(CFG_BYPASS_ENABLED))
        return;
    uint8_t want;
    bool forced = false;
    if (bp_state == BYPASS_UNKNOWN) { /* after power-up: always run into the closed end stop once */
        want = BYPASS_CLOSED;
        forced = true;
    } else if (cal_step != CS_IDLE) { /* original: closed during every calibration */
        want = BYPASS_CLOSED;
        forced = true;
    } else if (bp_mode == BYPASS_MODE_OPEN_FORCED) { /* user override, warning FAULT_BYPASS_OVERRIDE */
        want = BYPASS_OPEN;
        forced = true;
    } else if (bp_mode == BYPASS_MODE_OPEN) {
        /* manual open keeps the protection of the original: only while T1 > T min (draughts, condensation); below
         * it (0.5 K hysteresis) back to automatic, like the original summer mode below 14 degC */
        if (!t_ok(0) || temp[0] < c10_to_c100(cfg(CFG_BYPASS_TMIN)) - 50) {
            bp_mode = BYPASS_MODE_AUTO;
            send_event(EV_BYPASS_MODE_RESET, t_ok(0) ? temp[0] / 10 : PROTO_INVALID_I16);
            return;
        }
        want = BYPASS_OPEN;
        forced = true;
    } else if (bp_mode == BYPASS_MODE_CLOSED) {
        want = BYPASS_CLOSED;
        forced = true;
    } else if (t_ok(0) && t_ok(2)) {
        /* T max / T min beyond the limits of the original (forced) only with the dew point as protection (user
         * 10.12.2026): without it the limits of the original */
        int8_t dew = bypass_dew();
        int16_t tmax = c10_to_c100(dew < 0 ? cfg_original(CFG_BYPASS_TMAX) : cfg(CFG_BYPASS_TMAX));
        int16_t tmin = c10_to_c100(dew < 0 ? cfg_original(CFG_BYPASS_TMIN) : cfg(CFG_BYPASS_TMIN));
        bool open;
        if (cfg(CFG_BYPASS_GOAL) == 1) /* warm (own addition 10.12.2026): outdoor 2 K warmer, extract below T max */
            open = temp[0] > temp[2] + 200 && temp[2] < tmax && temp[0] > tmin;
        else /* cool, original 0x3800: T1 < T3 - 2 K and T3 > Tmax and T1 > Tmin */
            open = temp[0] < temp[2] - 200 && temp[2] > tmax && temp[0] > tmin;
        if (open && dew == 0)
            open = false;
        want = open ? BYPASS_OPEN : BYPASS_CLOSED;
    } else {
        want = BYPASS_CLOSED;
    }
    if (want == bp_state)
        return;
    if (!forced && (uint32_t)(now - bp_last_move_ms) < BYPASS_MIN_DWELL_MIN * 60000ul)
        return;
    bypass_start(want, now);
}

uint8_t control_set_bypass_mode(uint8_t mode)
{
    if (mode > BYPASS_MODE_OPEN_FORCED)
        return RES_BAD_VALUE;
    if (!cfg(CFG_BYPASS_ENABLED))
        return RES_NOT_POSSIBLE;
    /* manual open only if the outdoor air is warm enough (original: T1 > T min); otherwise BYPASS_MODE_OPEN_FORCED */
    if (mode == BYPASS_MODE_OPEN && (!t_ok(0) || temp[0] <= c10_to_c100(cfg(CFG_BYPASS_TMIN))))
        return RES_NOT_POSSIBLE;
    bp_mode = mode;
    return RES_OK;
}

/* ------------------------------------------------------------------------------------------------ calibration */

static void cal_report(uint8_t result)
{
    msg_calibration m;
    m.kind = cal_kind;
    m.result = result;
    m.point = cal_point;
    m.step = cal_step;
    m.rpm_exhaust = fan_rpm(FAN_EXHAUST);
    m.rpm_supply = fan_rpm(FAN_SUPPLY);
    m.out_exhaust = fan_get_output(FAN_EXHAUST);
    m.out_supply = fan_get_output(FAN_SUPPLY);
    m.dp_exhaust = dp[0];
    m.dp_supply = dp[1];
    m.dp_target = cfg(cal_point ? CFG_CAL_DP_LOW : CFG_CAL_DP_HIGH) * 100;
    proto_send(MSG_CALIBRATION, &m, sizeof m);
}

static void cal_finish(uint8_t result)
{
    calibration_data *c = calibration();
    if (result == CAL_RES_OK) {
        c->rpm_exhaust = cal_rpm[0];
        c->rpm_supply = cal_rpm[1];
        c->point = cal_point;
        c->status = CAL_OK;
        c->count++;
        if (cal_kind == CAL_KIND_INITIAL || filter_changed || !c->ref_exhaust) {
            c->ref_exhaust = cal_rpm[0];
            c->ref_supply = cal_rpm[1];
            filter_changed = false;
            c->service_start_h = hours_get(); /* service countdown restarts (original: 9000 h, Reg 40/41) */
        }
        calibration_save();
        /* counts as the weekly calibration of this day: one started by the XIAO as test of a firmware update in the
         * hour before is not repeated by the schedule */
        if (rtc_time_valid())
            weekly_last_day = (uint8_t)(rtc_now() / 86400u);
        fault_set(FAULT_PRESSURE_UNREACHABLE, false);
        fault_set(FAULT_ICING, false);
    } else if (cal_kind == CAL_KIND_INITIAL && result != CAL_RES_ABORTED && result != CAL_RES_PRECONDITION) {
        c->status = CAL_FAILED; /* original: status 6, Error 02 / 07 */
        calibration_save();
        if (result == CAL_RES_UNREACHABLE)
            fault_set(FAULT_PRESSURE_UNREACHABLE, true);
        if (result == CAL_RES_ICING)
            fault_set(FAULT_ICING, true);
    }
    /* regular calibration that failed: the old values stay valid (original) */
    cal_report(result);
    cal_step = CS_IDLE;
    state = STATE_NORMAL;
}

static uint8_t cal_precondition(void)
{
    if (psrc == PSRC_NONE)
        return CAL_RES_NO_SENSOR;
    /* original: weekly calibration only with T4 >= +2 degC, sequencer step 4 checks T1 >= 0 degC */
    if (!t_ok(0) || !t_ok(3) || temp[3] < 200 || temp[0] < 0)
        return CAL_RES_PRECONDITION;
    if (state == STATE_FROST || state == STATE_FROST_STOP || state == STATE_SUPPLY_COLD || state == STATE_FAN_FAULT ||
        state == STATE_MANUAL)
        return CAL_RES_PRECONDITION;
    return CAL_RES_OK;
}

uint8_t control_start_calibration(uint8_t kind)
{
    if (kind > CAL_KIND_INITIAL)
        return RES_BAD_VALUE;
    if (cal_step != CS_IDLE)
        return RES_BUSY;
    uint8_t pre = cal_precondition();
    if (pre != CAL_RES_OK) {
        cal_kind = kind;
        cal_report(pre);
        return pre == CAL_RES_NO_SENSOR ? RES_NO_HARDWARE : RES_NOT_POSSIBLE;
    }
    if (kind == CAL_KIND_REGULAR && calibration()->status != CAL_OK)
        return RES_NOT_POSSIBLE; /* a regular calibration needs a valid initial one */
    cal_kind = kind;
    cal_point = kind == CAL_KIND_INITIAL ? 0 : (calibration()->point & 1);
    cal_step = CS_BYPASS;
    cal_start_ms = cal_t = millis();
    state = STATE_CALIBRATION;
    cal_report(CAL_RES_RUNNING);
    return RES_OK;
}

uint8_t control_abort_calibration(void)
{
    if (cal_step == CS_IDLE)
        return RES_NOT_POSSIBLE;
    cal_finish(CAL_RES_ABORTED);
    return RES_OK;
}

static void calibration_step(uint32_t now)
{
    /* now is taken at the start of the main loop, the start command (proto_poll, same loop) sets cal_start_ms /
     * cal_t with millis(), i.e. a few ms later: signed, otherwise the difference wraps to ~49 days and the
     * calibration ends at once with TIMEOUT (initial: stored as failed; seen on the unit 05.12.2026) */
    int32_t run = (int32_t)(now - cal_start_ms);
    uint32_t dt = (int32_t)(now - cal_t) > 0 ? now - cal_t : 0;
    /* ul: int is 16 bit on the AVR, 30u * 60000u gave 30528 ms and ended every calibration after 30.5 s with
     * TIMEOUT (tap of the AVR link, unit 05.12.2026) */
    if (run > (int32_t)(30ul * 60000ul)) {
        cal_finish(CAL_RES_TIMEOUT);
        return;
    }
    if (psrc == PSRC_NONE || (faults & (FAULT_BIT(FAULT_FAN) | FAULT_BIT(FAULT_TEMP_SENSOR)))) {
        cal_finish(CAL_RES_ABORTED);
        return;
    }
    switch (cal_step) {
    case CS_BYPASS:
        fans[0].target = fans[1].target = 1200;
        if (!cfg(CFG_BYPASS_ENABLED) || (bp_state == BYPASS_CLOSED && !bp_phase)) {
            cal_step = CS_PRERUN;
            cal_t = now;
        }
        break;
    case CS_PRERUN: /* original sequencer step 0: both fans 1200 rpm, 60 s */
        fans[0].target = fans[1].target = 1200;
        if (dt >= 60000u) {
            cal_step = CS_REST;
            cal_t = now;
        }
        break;
    case CS_REST: /* original: fans off for 60 s (capture 03.12.2026); j7_zero_track() takes the zero point */
        fans[0].target = fans[1].target = 0;
        if (dt >= 60000u) {
            cal_step = CS_POINT;
            cal_t = now;
        }
        break;
    case CS_POINT: /* original step 5: start speeds 1700 / 1600 rpm, wait */
        cal_rpm[0] = 1700;
        cal_rpm[1] = 1600;
        fans[0].target = cal_rpm[0];
        fans[1].target = cal_rpm[1];
        if (dt >= 40000u) {
            cal_step = CS_REGULATE;
            cal_t = cal_cycle_ms = now;
            cal_ok_count = cal_sat_count = 0;
        }
        break;
    case CS_REGULATE: {
        fans[0].target = cal_rpm[0];
        fans[1].target = cal_rpm[1];
        if ((uint32_t)(now - cal_cycle_ms) < 5000u)
            break;
        cal_cycle_ms = now;
        int32_t target = cfg(cal_point ? CFG_CAL_DP_LOW : CFG_CAL_DP_HIGH) * 100; /* 0.1 Pa -> mPa */
        uint8_t limit = cal_kind == CAL_KIND_INITIAL ? 210 : 250;           /* original output limits */
        bool all_in = true, any_sat = false, slow = false;
        for (uint8_t i = 0; i < 2; i++) {
            if (dp[i] == PROTO_INVALID_I32) {
                all_in = false;
                continue;
            }
            int32_t err = target - labs(dp[i]);
            bool in_tol = labs(err) <= 1500; /* +-1.5 Pa (original tolerance unknown) */
            bool settled = abs((int16_t)fan_rpm(i) - (int16_t)fans[i].set) < 50 && fans[i].set == cal_rpm[i];
            if (!in_tol || !settled)
                all_in = false;
            if (in_tol && fan_rpm(i) < 1100)
                slow = true; /* original: pressure reached below 1100 rpm -> icing */
            bool sat = fan_get_output(i) >= limit;
            if (sat && err > 0)
                any_sat = true;
            if (!in_tol) {
                int32_t step = err * 15 / 1000; /* ~15 rpm per Pa (dp ~ n^2: ~0.035 Pa/rpm at 35 Pa) */
                if (step > 150)
                    step = 150;
                if (step < -150)
                    step = -150;
                if (step > 0 && sat)
                    step = 0; /* original: no further increase once the output limit is reached */
                cal_rpm[i] = clamp_u16((int32_t)cal_rpm[i] + step, 800, cfg(CFG_FAN_MAX_RPM));
            }
        }
        cal_sat_count = any_sat ? cal_sat_count + 1 : 0;
        cal_ok_count = all_in ? cal_ok_count + 1 : 0;
        cal_report(CAL_RES_RUNNING);
        if (cal_ok_count >= 2) {
            if (slow)
                cal_finish(CAL_RES_ICING);
            else {
                cal_rpm[0] = fan_rpm(0);
                cal_rpm[1] = fan_rpm(1);
                cal_finish(CAL_RES_OK);
            }
        } else if (cal_sat_count >= 6) {
            if (cal_kind == CAL_KIND_INITIAL && cal_point == 0) { /* original: high point failed -> low point */
                cal_point = 1;
                cal_step = CS_POINT;
                cal_t = now;
                cal_report(CAL_RES_RUNNING);
            } else {
                cal_finish(CAL_RES_UNREACHABLE);
            }
        }
        break;
    }
    default:
        break;
    }
}

static void weekly_calibration(uint32_t now)
{
    if (!cfg(CFG_WEEKLY_CAL) || calibration()->status != CAL_OK || cal_step != CS_IDLE || level == 0)
        return;
    if (rtc_time_valid()) {
        uint32_t t = rtc_now();
        uint32_t day = t / 86400u;
        uint8_t wd = (uint8_t)((day + 4u) % 7u);
        uint8_t hour = (uint8_t)((t % 86400u) / 3600u);
        if (wd == cfg(CFG_WEEKLY_CAL_DAY) && hour == cfg(CFG_WEEKLY_CAL_HOUR) && (uint8_t)day != weekly_last_day) {
            weekly_last_day = (uint8_t)day;
            if (control_start_calibration(CAL_KIND_REGULAR) == RES_OK)
                send_event(EV_CAL_SCHEDULED, 0);
        }
    } else if (time_reached(now, weekly_uptime_next_ms)) {
        /* deviation: without valid time every 7 days of uptime */
        weekly_uptime_next_ms = now + 7u * 86400000u;
        if (control_start_calibration(CAL_KIND_REGULAR) == RES_OK)
            send_event(EV_CAL_SCHEDULED, 1);
    }
}

/* ------------------------------------------------------------------------------------------------ fans */

static void fan_controller(uint8_t i, uint32_t now)
{
    fan_ctl *f = &fans[i];
    /* ramp the setpoint */
    if (f->set < f->target)
        f->set = (uint16_t)(f->target - f->set > RAMP_RPM_PER_STEP ? f->set + RAMP_RPM_PER_STEP : f->target);
    else if (f->set > f->target)
        f->set = (uint16_t)(f->set - f->target > RAMP_RPM_PER_STEP ? f->set - RAMP_RPM_PER_STEP : f->target);
    if (f->target == 0 && f->set < MIN_RUN_RPM)
        f->set = 0;

    if (manual) {
        fan_set_output(i, manual_out[i]);
        return;
    }
    if (!f->set) {
        fan_set_output(i, 0);
        f->integ = 0;
        return;
    }
    /* PI with feed forward; gains per 1000 rpm, see settings.c */
    float e = (float)f->set - (float)fan_rpm(i);
    float ff = (float)cfg(CFG_FAN_FF_GAIN) * (float)f->set / 1000.0f;
    float out = ff + (float)cfg(CFG_FAN_KP) * e / 1000.0f + f->integ;
    float lo = (float)cfg(CFG_FAN_MIN_OUTPUT), hi = 255.0f;
    float di = (float)cfg(CFG_FAN_KI) * e / 1000.0f * (STEP_MS / 1000.0f);
    if (!((out >= hi && di > 0) || (out <= lo && di < 0))) /* anti-windup */
        f->integ += di;
    out = ff + (float)cfg(CFG_FAN_KP) * e / 1000.0f + f->integ;
    if (out < lo)
        out = lo;
    if (out > hi)
        out = hi;
    fan_set_output(i, (uint8_t)(out + 0.5f));
    (void)now;
}

static void fan_monitor(uint32_t now)
{
    if (manual || state == STATE_FAN_FAULT)
        return;
    bool failed = false;
    for (uint8_t i = 0; i < 2; i++) {
        fan_ctl *f = &fans[i];
        if (fan_get_output(i) >= FAN_FAIL_OUTPUT && fan_rpm(i) < FAN_FAIL_RPM) {
            if (++f->fail_steps >= FAN_FAIL_S * (1000 / STEP_MS))
                failed = true;
        } else {
            f->fail_steps = 0;
        }
    }
    if (failed) {
        /* one fan alone would unbalance the house (only exhaust: under-pressure, only supply: moisture into
         * the building envelope) -> stop both (docs/neue-steuerung.md) */
        fault_set(FAULT_FAN, true);
        state = STATE_FAN_FAULT;
        if (cal_step != CS_IDLE)
            cal_finish(CAL_RES_ABORTED);
        fan_retries++;
        fan_retry_ms = now + FAN_RETRY_MIN * 60000ul;
        fans[0].fail_steps = fans[1].fail_steps = 0;
    }
}

/* ------------------------------------------------------------------------------------------------ heater */

static void update_heater(uint32_t now)
{
    /* As the original (code 0x0691, Task 6 0x38C7, analysis 13.12.2026): enabled while T1 < 0 degC or the step
     * counter is above 0. Every 255 s: T2 below the target (16 degC on all variants) -> counter +1 (max. 10) and
     * relay on; T2 above -> counter -1 and relay off; equal -> no change. Output = counter / 10 of full power: the
     * original drives P2.5 with 10 Hz PWM n/10, here 0-10 V = n * 1 V on J8 pin 5. Relay K4 (J3 pin 1/4, original
     * P2.2) follows the steps. Off at once in the frost cycle, with the supply fan standing or on a fault.
     * The manual (BIA 2015 p. 19: T1 < +10 degC, T4 between 5 and 2 degC, 60 s) describes something else; the code
     * of the original wins (user 13.12.2026). */
    if (!cfg(CFG_HEATER_ENABLED)) {
        heater_n = 0;
        heater_relay = false;
    } else {
        bool blocked = state != STATE_NORMAL || fan_rpm(FAN_SUPPLY) < MIN_RUN_RPM ||
                       (faults & (FAULT_BIT(FAULT_FAN) | FAULT_BIT(FAULT_TEMP_SENSOR))) || !t_ok(0) || !t_ok(1);
        if (blocked) {
            heater_n = 0;
            heater_relay = false;
            heater_step_ms = now; /* first step HEATER_STEP_S after the block ends */
        } else if (time_reached(now, heater_step_ms + HEATER_STEP_S * 1000ul)) {
            heater_step_ms = now;
            if (temp[0] < c10_to_c100(cfg(CFG_HEATER_T1_ON)) || heater_n > 0) {
                int16_t target = c10_to_c100(cfg(CFG_HEATER_T2_TARGET));
                if (temp[1] < target) {
                    if (heater_n < 10)
                        heater_n++;
                    heater_relay = true;
                } else if (temp[1] > target) {
                    if (heater_n > 0)
                        heater_n--;
                    heater_relay = false;
                }
            } else {
                heater_relay = false;
            }
        }
    }
    bool was = heater_on;
    heater_on = heater_n > 0;
    if (was && !heater_on)
        heater_postrun_until = now + HEATER_POSTRUN_S * 1000ul; /* own addition: let the fan carry the heat away */
    heater_mv = heater_n * 1000.0f;
    dac_set_out_mv((uint16_t)heater_mv);
    drv_set(DRV_K4_bm, heater_relay);
}

/* ------------------------------------------------------------------------------------------------ main step */

static void update_state(uint32_t now)
{
    /* manual test mode */
    if (manual && time_reached(now, manual_until))
        manual = false;
    if (manual) {
        int32_t m = 0;
        for (uint8_t i = 0; i < 2; i++)
            if (dp[i] != PROTO_INVALID_I32 && labs(dp[i]) > m)
                m = labs(dp[i]);
        if (psrc == PSRC_NONE || m > MANUAL_DP_MAX_MPA) {
            if (++manual_dp_steps >= MANUAL_DP_S * (1000 / STEP_MS)) {
                manual = false;
                manual_dp_steps = 0;
                send_event(EV_MANUAL_CLOSED, m);
            }
        } else {
            manual_dp_steps = 0;
        }
    }
    if (manual) {
        state = STATE_MANUAL;
        return;
    }
    if (state == STATE_MANUAL)
        state = STATE_NORMAL;

    /* fan fault: retry after a pause, lock out after FAN_RETRIES */
    if (state == STATE_FAN_FAULT) {
        if (fan_retries < FAN_RETRIES && time_reached(now, fan_retry_ms)) {
            state = STATE_NORMAL;
            fault_set(FAULT_FAN, false);
        }
        return;
    }
    if (cal_step != CS_IDLE) {
        state = STATE_CALIBRATION;
        return;
    }

    /* fireplace setting: 4 h off instead of the frost cycle (below) */
    if (state == STATE_FROST_STOP) {
        if (time_reached(now, frost_stop_until_ms)) {
            state = STATE_NORMAL;
            send_event(EV_FROST_END, t_ok(3) ? temp[3] : 0);
        }
        return;
    }
    /* supply air too cold (original Error 08): fans off for a while, then a test interval */
    if (state == STATE_SUPPLY_COLD) {
        if (time_reached(now, cold_until_ms)) {
            state = STATE_NORMAL;
            cold_test_until_ms = now + SUPPLY_COLD_TEST_S * 1000ul;
            cold_steps = 0;
        }
        return;
    }
    bool running = level > 0;
    bool guard = running; /* the protective checks below run as in the original */
#if P300_KINDLE
    /* Optional kindling aid only (not in the released builds, protocol.h): it pauses the supply-cold, fireplace and
     * frost checks. Whoever builds it in is responsible for the safety check of that operation. */
    guard = guard && !kindle_on(now);
#endif
    bool testing = !time_reached(now, cold_test_until_ms);
    if (guard && t_ok(1) && temp[1] < c10_to_c100(cfg(CFG_SUPPLY_COLD)) && frost_phase == 0) {
        if (!testing && ++cold_steps >= SUPPLY_COLD_DEBOUNCE_S * (1000 / STEP_MS)) {
            state = STATE_SUPPLY_COLD;
            cold_until_ms = now + (uint32_t)cfg(CFG_SUPPLY_COLD_OFF_MIN) * 60000u;
            fault_set(FAULT_SUPPLY_COLD, true);
            return;
        }
    } else {
        cold_steps = 0;
        if (!testing && t_ok(1) && temp[1] >= c10_to_c100(cfg(CFG_SUPPLY_COLD)) + 100)
            fault_set(FAULT_SUPPLY_COLD, false);
    }

    /* fireplace setting (Reg 13 bit 0, original 0x033D / 0x3CA3, manual p. 19): T4 below the frost limit switches
     * the unit off for 240 min at once (state 0x0A on the remote control) instead of throttling the supply air, which
     * would put the house under negative pressure. Afterwards it starts again; if T4 is still too cold, the next
     * 240 min follow (as the original, no test interval). */
    if ((cfg(CFG_FIREPLACE) & 1) && frost_phase == 0 && guard && t_ok(3) && temp[3] < c10_to_c100(cfg(CFG_FROST_ON))) {
        state = STATE_FROST_STOP;
        frost_stop_until_ms = now + FROST_STOP_MIN * 60000ul;
        frost_steps = 0;
        send_event(EV_FROST_START, temp[3]);
        return;
    }
    /* frost protection (original 0x3CA3 / 0x30F1) */
    if (frost_phase == 0) {
        if (guard && t_ok(3) && temp[3] < c10_to_c100(cfg(CFG_FROST_ON))) {
            if (++frost_steps >= (uint32_t)cfg(CFG_FROST_DELAY_S) * (1000 / STEP_MS)) {
                frost_phase = 1;
                frost_limit = fans[FAN_SUPPLY].set ? fans[FAN_SUPPLY].set : flow_to_rpm(FAN_SUPPLY, flow_sup);
                send_event(EV_FROST_START, temp[3]);
            }
        } else {
            frost_steps = 0;
        }
    } else if (frost_phase == 1) {
        if (t_ok(3) && temp[3] > c10_to_c100(cfg(CFG_FROST_OFF)))
            frost_phase = 2;
    } else if (frost_phase == 2 && frost_limit >= flow_to_rpm(FAN_SUPPLY, flow_sup)) {
        frost_phase = 0;
        frost_steps = 0;
        send_event(EV_FROST_END, t_ok(3) ? temp[3] : 0);
    }
    if (!running && frost_phase) {
        frost_phase = 0;
        frost_steps = 0;
    }

    state = frost_phase ? STATE_FROST : running ? STATE_NORMAL : STATE_OFF;
}

static void update_fan_targets(void)
{
    flow_ex = auto_flow ? auto_flow : level_flow(level);
    flow_sup = (uint16_t)((uint32_t)flow_ex * cfg(CFG_SUPPLY_RATIO_PCT) / 100u);

    switch (state) {
    case STATE_CALIBRATION:
        return; /* targets come from calibration_step() */
    case STATE_SUPPLY_COLD:
    case STATE_FROST_STOP:
    case STATE_FAN_FAULT:
    case STATE_STARTUP:
    case STATE_OFF:
        fans[0].target = fans[1].target = 0;
        flow_ex = flow_sup = 0;
        return;
    default:
        break;
    }
    fans[FAN_EXHAUST].target = flow_to_rpm(FAN_EXHAUST, flow_ex);
    fans[FAN_SUPPLY].target = flow_to_rpm(FAN_SUPPLY, flow_sup);
    /* summer mode (remote control, T1 >= 15 degC): supply fan off; SOS: extract fan off (capture) */
    if (remote.summer) {
        fans[FAN_SUPPLY].target = 0;
        flow_sup = 0;
    }
    if (remote.sos || kindle_on(millis())) { /* SOS / kindling aid: overpressure in the house */
        fans[FAN_EXHAUST].target = 0;
        flow_ex = 0;
    }

    if (state == STATE_FROST) {
        uint16_t ex_min = (uint16_t)cfg(CFG_FROST_EXHAUST_MIN_RPM);
        if (fans[FAN_EXHAUST].target < ex_min)
            fans[FAN_EXHAUST].target = ex_min;
        uint16_t sup_min = (uint16_t)cfg(CFG_FROST_SUPPLY_MIN_RPM);
        if (frost_phase == 1 && frost_limit > sup_min) /* 30 rpm per second down */
            frost_limit = frost_limit - sup_min > 8 ? frost_limit - 8 : sup_min;
        else if (frost_phase == 2)
            frost_limit += 8;
        if (fans[FAN_SUPPLY].target > frost_limit)
            fans[FAN_SUPPLY].target = frost_limit;
    }
    /* pre-heater running or in post-run: minimum supply speed (manual p. 19: air speed >= 1.5 m/s) */
    if (heater_on || !time_reached(millis(), heater_postrun_until)) {
        uint16_t m = (uint16_t)cfg(CFG_HEATER_MIN_SUPPLY_RPM);
        if (fans[FAN_SUPPLY].target < m)
            fans[FAN_SUPPLY].target = m;
    }
}

/* Bypass plausibility (own addition, the original cannot see the flap: 3-point motor without feedback, a flap that
 * does not close only shows as Error 02 at the next calibration). In steady operation with the flap at rest:
 *  - closed (winter): heat recovery (T2 - T1) / (T3 - T1) below BP_ETA_MIN_PCT;
 *  - open (summer): heat recovery above BP_ETA_MAX_PCT.
 * Unit 05.12.2026: original 78 % (1 / 15 / 19 degC) with the flap closed; flap opened by command: T2 fell from 10.7
 * to 6.8 degC within 2.5 min (T1 0.9, T3 18.6). The supply pressure is no criterion: it changed its sign with the
 * flap (-9.3 -> +12.4 Pa), it is not a flow nozzle like the extract side. Needs T3 - T1 >= BP_DT_MIN_C10; the state
 * must hold BP_HOLD_MIN minutes. Thresholds are assumptions from that one day. */
#define BP_ETA_MIN_PCT 60
#define BP_ETA_MAX_PCT 70
#define BP_DT_MIN_C10 80      /* 8 K between extract and outdoor air */
#define BP_SETTLE_MIN 15      /* after a flap move, a level change or the start */
#define BP_HOLD_MIN 30

static void bypass_plausibility(uint32_t now)
{
    static uint16_t bad_steps, good_steps; /* in seconds (counted every 4th step) */
    static uint8_t div, last_level;
    static uint32_t settle_ms;
    if (++div < 1000u / STEP_MS)
        return;
    div = 0;
    if (level != last_level || bp_phase || state != STATE_NORMAL) {
        last_level = level;
        settle_ms = now;
    }
    bool rest = bp_state == BYPASS_CLOSED || bp_state == BYPASS_OPEN;
    bool running = level > 0 && fan_rpm(FAN_EXHAUST) > 800 && fan_rpm(FAN_SUPPLY) > 800;
    bool temps = t_ok(0) && t_ok(1) && t_ok(2) && temp[2] - temp[0] >= BP_DT_MIN_C10 * 10;
    if (!cfg(CFG_BYPASS_ENABLED) || !rest || !running || !temps || state != STATE_NORMAL ||
        (uint32_t)(now - settle_ms) < BP_SETTLE_MIN * 60000ul ||
        (uint32_t)(now - bp_last_move_ms) < BP_SETTLE_MIN * 60000ul) {
        bad_steps = good_steps = 0; /* no verdict: the warning keeps its state */
        return;
    }
    int32_t eta = ((int32_t)temp[1] - temp[0]) * 100 / ((int32_t)temp[2] - temp[0]);
    bool bad;
    if (bp_state == BYPASS_CLOSED)
        bad = eta < BP_ETA_MIN_PCT;
    else
        bad = eta > BP_ETA_MAX_PCT;
    if (bad) {
        good_steps = 0;
        if (bad_steps < 0xFFFFu && ++bad_steps >= BP_HOLD_MIN * 60u)
            fault_set(FAULT_BYPASS_IMPLAUSIBLE, true);
    } else {
        bad_steps = 0;
        if (good_steps < 0xFFFFu && ++good_steps >= BP_HOLD_MIN * 60u)
            fault_set(FAULT_BYPASS_IMPLAUSIBLE, false);
    }
}

static void update_misc_faults(void)
{
    calibration_data *c = calibration();
    fault_set(FAULT_UNCALIBRATED, c->status != CAL_OK);
    fault_set(FAULT_RTC, rtc_present() && !rtc_time_valid());
    int16_t fp = PROTO_INVALID_I16;
    if (c->status == CAL_OK && c->ref_exhaust && c->ref_supply) {
        int32_t a = ((int32_t)c->rpm_exhaust - c->ref_exhaust) * 1000 / c->ref_exhaust;
        int32_t b = ((int32_t)c->rpm_supply - c->ref_supply) * 1000 / c->ref_supply;
        fp = (int16_t)(a > b ? a : b);
    }
    fault_set(FAULT_FILTER, fp != PROTO_INVALID_I16 && fp > cfg(CFG_FILTER_WARN_PCT) * 10);
    /* bypass safety of the original left: forced open, or T max / T min forced outside the original limits */
    fault_set(FAULT_BYPASS_OVERRIDE, bp_mode == BYPASS_MODE_OPEN_FORCED || cfg_outside_original());
}

void control_init(void)
{
    boot_ms = step_ms = millis();
    for (uint8_t i = 0; i < 4; i++)
        temp[i] = PROTO_INVALID_I16;
    dp[0] = dp[1] = PROTO_INVALID_I32;
    level = (uint8_t)cfg(CFG_FALLBACK_LEVEL);
    memcpy(remote.programs, programs(), sizeof remote.programs);
    p300_remote_init(&remote, level, minutes(boot_ms));
    remote.standby_h = (uint8_t)cfg(CFG_STANDBY_H);
    weekly_uptime_next_ms = boot_ms + 7u * 86400000u;
    fan_set_output(FAN_EXHAUST, 0);
    fan_set_output(FAN_SUPPLY, 0);
    dac_set_out_mv(0);
    control_set_io(IO_INPUT_PULLUP);
    if (settings_defaults_loaded())
        fault_set(FAULT_CONFIG, true);
}

void control_task(uint32_t now)
{
    /* bypass timing runs at full loop rate */
    if (bp_phase)
        bypass_drive(now);
    if ((uint32_t)(now - step_ms) < STEP_MS)
        return;
    step_ms += STEP_MS;
    if ((uint32_t)(now - step_ms) > STEP_MS) /* catch up after a long block without bursting */
        step_ms = now;

    fan_tacho_task(now);
    update_temperatures();
    j7_zero_track();
    update_pressure();
    remote_tick(now);
    update_level(now);

    if (state == STATE_STARTUP) {
        /* fans stay at 0 V until the analog inputs are valid (J2 pin 1/2 are permanently on L, like the
         * original; the fans are stopped via 0 V only). With the J7 board also until its zero point is measured
         * (fans still coasting after a short power cut: at most J7_ZERO_BOOT_MAX_S). */
        uint32_t up = now - boot_ms;
        bool zero_wait = control_j7_present() && j7_zero_valid != 3u && up < J7_ZERO_BOOT_MAX_S * 1000ul;
        static bool zero_beeped;
        if (zero_wait && analog_ready() && !zero_beeped) {
            zero_beeped = true;
            signal_beep(1, 500, 0); /* long beep: zero point measurement starts (power-up beep is 100 ms) */
        }
        /* start delay (CFG_STARTUP_DELAY_S, at least 2 s): time to close the housing after switching on; two short
         * beeps when the fans are released */
        if (analog_ready() && up >= (uint32_t)cfg(CFG_STARTUP_DELAY_S) * 1000ul && !zero_wait) {
            state = STATE_NORMAL;
            signal_beep(2, 150, 150);
        }
    } else {
        update_state(now);
        if (state == STATE_CALIBRATION)
            calibration_step(now);
        else
            weekly_calibration(now);
    }
    update_bypass(now);
    update_heater(now);
    update_fan_targets();
    fan_controller(FAN_EXHAUST, now);
    fan_controller(FAN_SUPPLY, now);
    fan_monitor(now);
    bypass_plausibility(now);
    update_misc_faults();
    bool error = (faults & ~FAULT_WARNINGS) != 0;
    irq_line(error);
    /* alarm relay K1 (J3 3/6, COM/NO): closes on any error, not on warnings (original: "external alarm
     * forwarding", manual p. 20) */
    drv_set(DRV_K1_bm, error);
}

/* ------------------------------------------------------------------------------------------------ commands */

void control_clear_faults(void)
{
    fan_retries = 0;
    if (state == STATE_FAN_FAULT) {
        state = STATE_NORMAL;
        fault_set(FAULT_FAN, false);
    }
    if (calibration()->status == CAL_FAILED) {
        calibration()->status = CAL_NONE;
        calibration_save();
    }
    fault_set(FAULT_PRESSURE_UNREACHABLE, false);
    fault_set(FAULT_ICING, false);
    fault_set(FAULT_I2C, false);
    fault_set(FAULT_CONFIG, false);
}

void control_filter_changed(void) { filter_changed = true; }

uint8_t control_fan_manual(bool enable, uint8_t out_exhaust, uint8_t out_supply)
{
    if (enable && cal_step != CS_IDLE)
        return RES_BUSY;
    if (enable && psrc == PSRC_NONE)
        return RES_NO_HARDWARE; /* the open housing cannot be checked */
    if (enable && !manual)
        manual_dp_steps = 0;
    manual = enable;
    manual_out[FAN_EXHAUST] = out_exhaust;
    manual_out[FAN_SUPPLY] = out_supply;
    manual_until = millis() + MANUAL_TIMEOUT_MIN * 60000ul;
    return RES_OK;
}

uint8_t control_set_output(uint8_t output, bool on)
{
    switch (output) {
    case OUT_EXT1: drv_set(DRV_EXT1_bm, on); return RES_OK;
    case OUT_EXT2: drv_set(DRV_EXT2_bm, on); return RES_OK;
    case OUT_K4:
        if (cfg(CFG_HEATER_ENABLED))
            return RES_LOCKED;
        drv_set(DRV_K4_bm, on);
        return RES_OK;
    default: return RES_BAD_VALUE;
    }
}

uint8_t control_set_io(uint8_t mode)
{
    switch (mode) {
    case IO_INPUT:
        IO_PORT.DIRCLR = IO_bm;
        IO_PINCTRL = 0;
        break;
    case IO_INPUT_PULLUP:
        IO_PORT.DIRCLR = IO_bm;
        IO_PINCTRL = PORT_PULLUPEN_bm;
        break;
    case IO_ANALOG:
        IO_PORT.DIRCLR = IO_bm;
        IO_PINCTRL = PORT_ISC_INPUT_DISABLE_gc;
        break;
    case IO_OUTPUT_LOW:
        IO_PINCTRL = 0;
        IO_PORT.OUTCLR = IO_bm;
        IO_PORT.DIRSET = IO_bm;
        break;
    case IO_OUTPUT_HIGH:
        IO_PINCTRL = 0;
        IO_PORT.OUTSET = IO_bm;
        IO_PORT.DIRSET = IO_bm;
        break;
    default:
        return RES_BAD_VALUE;
    }
    io_mode = mode;
    analog_enable_io(mode == IO_ANALOG);
    return RES_OK;
}

/* ------------------------------------------------------------------------------------------------ reporting */

void control_fill_status(msg_status *s)
{
    memset(s, 0, sizeof *s);
    s->state = state;
    s->level = level;
    s->level_source = level_src;
    if (req_active)
        s->request_left_min = req_until_ms ? (uint16_t)((req_until_ms - millis()) / 60000u + 1u) : 0xFFFF;
    s->faults = faults;
    s->bypass_state = bp_state;
    s->bypass_mode = bp_mode;
    s->drivers = (uint8_t)((drv_get(DRV_K1_bm) ? 0x01 : 0) | (drv_get(DRV_K2_bm) ? 0x02 : 0) |
                           (drv_get(DRV_K3_bm) ? 0x04 : 0) | (drv_get(DRV_K4_bm) ? 0x08 : 0) |
                           (drv_get(DRV_EXT1_bm) ? 0x10 : 0) | (drv_get(DRV_EXT2_bm) ? 0x20 : 0) |
                           (drv_get(DRV_BZ_bm) ? 0x40 : 0));
    calibration_data *c = calibration();
    s->cal_status = c->status;
    s->cal_point = c->point;
    s->filter_pct10 = PROTO_INVALID_I16;
    if (c->status == CAL_OK && c->ref_exhaust && c->ref_supply) {
        int32_t a = ((int32_t)c->rpm_exhaust - c->ref_exhaust) * 1000 / c->ref_exhaust;
        int32_t b = ((int32_t)c->rpm_supply - c->ref_supply) * 1000 / c->ref_supply;
        s->filter_pct10 = (int16_t)(a > b ? a : b);
    }
    s->pressure_source = psrc;
    s->heater_active = heater_on;
    s->heater_mv = (uint16_t)heater_mv;
    uint32_t now_min = minutes(millis());
    s->p300_level = remote.level;
    s->program = remote.program;
    s->remote_flags = (uint8_t)((remote.summer ? REMOTE_SUMMER : 0) | (remote.sos ? REMOTE_SOS : 0) |
                                (remote.level == 0 ? REMOTE_STANDBY : 0) |
                                (remote.level == P300_LEVEL_1F && p300_remote_fan_level(&remote, now_min) == 0
                                     ? REMOTE_1F_OFF : 0) |
                                (kindle_on(millis()) ? REMOTE_KINDLE : 0));
    s->standby_left_min = p300_remote_standby_left(&remote, now_min);
    s->settings_crc = settings_crc();
    s->ctrl_active = ctrl_active;
    s->ctrl_disabled = ctrl_off;
    s->ctrl_funcs = (uint8_t)cfg(CFG_CTRL_FUNCS);
    s->auto_flow = auto_flow;
    if (xf_flow)
        s->xiao_flow_left_min = xf_until_ms ? (uint16_t)((xf_until_ms - millis()) / 60000u + 1u) : 0xFFFF;
}

void control_fill_fans(msg_fans *f)
{
    f->flow_exhaust = flow_ex;
    f->flow_supply = flow_sup;
    f->rpm_set_exhaust = fans[FAN_EXHAUST].set;
    f->rpm_exhaust = fan_rpm(FAN_EXHAUST);
    f->rpm_set_supply = fans[FAN_SUPPLY].set;
    f->rpm_supply = fan_rpm(FAN_SUPPLY);
    f->out_exhaust = fan_get_output(FAN_EXHAUST);
    f->out_supply = fan_get_output(FAN_SUPPLY);
}

void control_fill_temps(msg_temps *t) { memcpy(t->t, temp, sizeof temp); }

void control_fill_pressure(msg_pressure *p)
{
    p->source = psrc;
    p->sdp_exhaust = sdp_mpa(0);
    p->sdp_supply = sdp_mpa(1);
    bool j7 = control_j7_present();
    p->j7_exhaust = j7 ? j7_mpa(ADC_CH_P1) : PROTO_INVALID_I32;
    p->j7_supply = j7 ? j7_mpa(ADC_CH_P2) : PROTO_INVALID_I32;
    p->j7_zero_1_mv = j7_zero[0];
    p->j7_zero_2_mv = j7_zero[1];
    p->j7_zero_valid = j7_zero_valid;
}

void control_fill_analog(msg_analog *a)
{
    a->j8_aq_mv = board_mv(ADC_CH_AQ, DIV_J8_NUM, DIV_J8_DEN);
    a->j8_rh_mv = board_mv(ADC_CH_RH, DIV_J8_NUM, DIV_J8_DEN);
    a->j8_vol_mv = board_mv(ADC_CH_VOL, DIV_J8_NUM, DIV_J8_DEN);
    a->j7_1_mv = board_mv(ADC_CH_P1, DIV_J7_NUM, DIV_J7_DEN);
    a->j7_2_mv = board_mv(ADC_CH_P2, DIV_J7_NUM, DIV_J7_DEN);
    a->io_mode = io_mode;
    if (io_mode == IO_ANALOG)
        a->io_value = analog_pin_mv(ADC_CH_IO);
    else
        a->io_value = (IO_PORT.IN & IO_bm) ? 1 : 0;
    a->mcu_c10 = analog_mcu_c10();
    a->ram_free = ram_free_min();
}
