#include "demand.h"

#include <math.h>
#include <string.h>

#include "co2.h"
#include "control.h"
#include "protocol.h"
#include "proto.h"
#include "sensors.h"
#include "settings.h"

/* PI per target, demand u in 0..U_MAX; integration once a minute. Gains (assumptions, to be tuned on the unit):
 * CO2 100 ppm above target -> 40 % at once, +40 % per 10 min; humidity 10 % above -> 50 %, +50 % per 10 min. */
#define U_MAX 10000
#define CO2_KP 40   /* per ppm */
#define CO2_KI 4    /* per ppm and minute */
#define RH_KP 500   /* per %RH */
#define RH_KI 50    /* per %RH and minute */
#define VOC_KP 100   /* per index point: 50 above the target -> 50 % at once */
#define VOC_KI 10
#define NOX_KP 200   /* NOx index rises less (1 = normal) */
#define NOX_KI 20
#define OUT_VOC_HIGH 200 /* outdoor index above it: outdoor event (smoke, traffic), more air would bring it in */
#define OUT_NOX_HIGH 50
#define CO2_SETTLE_MS 180000ul /* after the fans start: the duct holds still air, the reading means nothing */
/* smoke protection (CFG_SMOKE_VOC, user 19.12.2026). Outdoor VOC index of one week (13.-19.12.2026): passing cars
 * gave peaks of 260-450 that were above 200 for 1-6 min, fires in the neighbourhood stayed above 250 for 15 min to
 * 2 h. A minimum time above the threshold (not a mean: one car would lift a 10 min mean by 100) separates them. */
#define SMOKE_ON_MS 600000ul   /* 10 min continuously at or above the threshold */
#define SMOKE_OFF_MS 1200000ul /* 20 min continuously below 3/5 of it */

typedef struct {
    int32_t i;  /* integral part 0..U_MAX */
    int32_t u;  /* output 0..U_MAX, -1 = off */
} pi_t;

static pi_t pi_co2, pi_rh, pi_dry, pi_voc, pi_nox;
static bool out_bad;
static bool smoke;                       /* smoke protection active */
static uint32_t smoke_t, smoke_seen_ms;  /* since when the condition for a change holds; last check */
static bool pa_lim; /* control.c holds the flow below the pressure limit */
void demand_pa_limited(bool on) { pa_lim = on; } /* VOC / NOx outdoors raised: no raise for VOC / NOx */
static uint8_t cur_level;
static uint32_t cfg_sig;       /* settings in use (demand_flow) */
static uint16_t co2_rt_seen = 0xFFFF;
static bool restarted;         /* the control started anew: control.c applies the flow at once */
bool demand_restarted(void)
{
    bool r = restarted;
    restarted = false;
    return r;
}
static uint32_t tick_ms, run_since_ms;
static bool running_before, co2_hold, have_tick;
static uint16_t co2_rt = 0xFFFF; /* runtime target from the XIAO */
static msg_demand rep;
enum { RH_EX_DRIES, RH_EX_WETS, RH_EX_NONE };
static uint8_t rh_ex; /* effect of air exchange on the humidity of the extract air */

#define CO2_TARGET_OUTDOOR 1 /* profile / runtime CO2 target: towards CFG_CO2_OUTDOOR */

static float dew_c(int16_t t_c100, uint16_t rh_c100) /* Magnus, as the bypass in control.c */
{
    float t = t_c100 / 100.0f, r = rh_c100 < 100 ? 1.0f : rh_c100 / 100.0f;
    float g = logf(r / 100.0f) + 17.62f * t / (243.12f + t);
    return 243.12f * g / (17.62f - g);
}

int32_t demand_cfg(uint8_t id)
{
    int32_t v = cfg(id);
    if (v || id < CFG_PROFILE || id >= CFG_PROFILE + 3 * PROF_COUNT)
        return v;
    uint8_t lv = (uint8_t)(1 + (id - CFG_PROFILE) / PROF_COUNT), k = (uint8_t)((id - CFG_PROFILE) % PROF_COUNT);
    /* defaults: night level 1-2, normal level 1-3, airing level 2-3 */
    if (k == PROF_FLOW_MIN)
        return level_flow(lv == 3 ? 2 : 1);
    if (k == PROF_FLOW_MAX)
        return level_flow(lv == 1 ? 2 : 3);
    return v;
}

static int32_t clampu(int32_t v) { return v < 0 ? 0 : v > U_MAX ? U_MAX : v; }

static void pi_off(pi_t *p)
{
    p->i = 0;
    p->u = -1;
}

/* e: error in units of the gains (positive = more flow needed) */
/* control curves (CFG_DEMAND_CURVE, user 10.12.2026): how important the target is, quiet or fast.
 * gain: % of the gains above; dead: the error counts only beyond (CO2 ppm, RH %, VOC / NOx x 1/3 ppm units: index
 * points / 3); aim: CO2 aims this far below the target; leak: the integral loses 1/2^leak per minute (rests at the
 * lowest flow that holds), 0 none; up / down: ramp of the flow in m3/h per minute (control.c). */
typedef struct {
    uint16_t gain;
    uint8_t dead, aim, leak, up, down;
} curve_t;
static const curve_t CURVES[5] = {
    {50, 100, 0, 5, 10, 5},  /* tolerant: only well above the target, gently */
    {60, 0, 0, 5, 10, 5},    /* quiet: slow rise, settles at the lowest flow that holds */
    {100, 0, 0, 6, 20, 10},  /* balanced */
    {200, 0, 0, 0, 40, 20},  /* fast */
    {300, 0, 50, 0, 60, 30}, /* strict: aims 50 ppm below the CO2 target */
};
static const curve_t *curve(void)
{
    int32_t c = cfg(CFG_DEMAND_CURVE);
    return &CURVES[c < 0 || c > 4 ? 3 : c];
}
uint8_t demand_ramp_up(void) { return curve()->up; }
uint8_t demand_ramp_down(void) { return curve()->down; }

/* error after the dead band of the curve (dead in the units of the target, scaled by k / 100) */
static int32_t dead(int32_t e, int32_t k100)
{
    int32_t d = (int32_t)curve()->dead * k100 / 100;
    return e > d ? e - d : e < 0 ? e : 0;
}

static void pi_step(pi_t *p, int32_t e, int32_t kp, int32_t ki, bool integrate)
{
    const curve_t *c = curve();
    kp = kp * c->gain / 100;
    ki = ki * c->gain / 100;
    if (e < 0)
        ki *= 2; /* below the target the integral falls twice as fast (10.12.2026: target raised from 500 to 650 ppm,
                  * the flow stayed at 172 m3/h) */
    if (p->u < 0)
        p->i = 0;
    if (integrate && c->leak)
        p->i -= p->i >> c->leak;
    else if (p == &pi_co2 && ki == 0)
        p->i = 0; /* proportional only (outdoor target): no start value either */
    if (integrate)
        p->i = clampu(p->i + ki * e);
    p->u = clampu(p->i + kp * e);
}

static uint8_t pct(const pi_t *p) { return p->u < 0 ? 0xFF : (uint8_t)((p->u + 50) / 100); }

void demand_idle(void)
{
    pi_off(&pi_co2);
    pi_off(&pi_rh);
    pi_off(&pi_dry);
    pi_off(&pi_voc);
    pi_off(&pi_nox);
    cur_level = 0;
    have_tick = false;
    memset(&rep, 0, sizeof rep);
    rep.co2 = rep.rh = rep.voc = rep.nox = rep.dry = 0xFF;
    rep.rh_c100 = 0xFFFF;
}

uint8_t demand_set_co2(uint16_t ppm)
{
    if (ppm != 0xFFFF && ppm != 0 && ppm != CO2_TARGET_OUTDOOR && (ppm < 400 || ppm > 2000))
        return RES_BAD_VALUE;
    co2_rt = ppm;
    return RES_OK;
}

void demand_link_lost(void) { co2_rt = 0xFFFF; }

uint16_t demand_flow(uint32_t now, uint8_t lv, const uint16_t lf[3], bool fans_running)
{
    /* settings of the profile, the curve and the runtime CO2 target: a change restarts the control like a new level
     * (10.12.2026: a target saved in the Control tab took effect only at the next level change, the integral of the
     * old target held the flow for minutes) */
    uint32_t sig = 2166136261u;
    for (uint8_t k = 0; k < PROF_COUNT; k++)
        sig = (sig ^ (uint32_t)cfg(CFG_PROF(lv, k))) * 16777619u;
    sig = (sig ^ (uint32_t)cfg(CFG_DEMAND_CURVE)) * 16777619u;
    if (lv != cur_level) { /* new profile: start from zero (the ramp in control.c keeps the change smooth) */
        demand_idle();
        co2_rt = 0xFFFF; /* a runtime CO2 target holds until the level changes (user 10.12.2026) */
        cur_level = lv;
        restarted = true;
    } else if (sig != cfg_sig || co2_rt != co2_rt_seen) {
        uint16_t keep = co2_rt;
        demand_idle();
        co2_rt = keep;
        cur_level = lv;
        restarted = true;
    }
    cfg_sig = sig;
    co2_rt_seen = co2_rt;
    uint16_t fmin = (uint16_t)demand_cfg(CFG_PROF(lv, PROF_FLOW_MIN)), fmax = (uint16_t)demand_cfg(CFG_PROF(lv, PROF_FLOW_MAX));
    if (fmin > fmax)
        fmin = fmax;

    /* still air in the duct: CO2 only counts 3 min after the fans run */
    if (fans_running && !running_before)
        run_since_ms = now;
    running_before = fans_running;
    co2_hold = !fans_running || (uint32_t)(now - run_since_ms) < CO2_SETTLE_MS;

    bool integrate = !have_tick || (uint32_t)(now - tick_ms) >= 60000ul;
    if (integrate) {
        tick_ms = now;
        integrate = have_tick; /* the first call only sets the time */
        have_tick = true;
    }

    /* smoke protection: the outdoor VOC index must stay at or above the threshold for SMOKE_ON_MS, then below 3/5 of
     * it for SMOKE_OFF_MS. Without the sensor or switched off it ends; after a pause of the demand control (fixed mode,
     * 1F, off) the state stays and its timer starts anew. At low flow the sensor at T1 sees the smoke a little weaker (19.12.2026: 1F, the index
     * fell less than with the fire going out), so the release may come early; then it starts again after 10 min. */
    uint16_t ov, on, sthr = (uint16_t)cfg(CFG_SMOKE_VOC);
    bool have_out = sthr && sgp41_at_place(SMAP_LOC_OUTDOOR, &ov, &on);
    if (!have_out || (uint32_t)(now - smoke_seen_ms) > 10000ul) {
        smoke = smoke && have_out;
        smoke_t = now;
    } else if (smoke ? ov >= sthr * 3u / 5u : ov < sthr)
        smoke_t = now; /* no reason for a change */
    else if ((uint32_t)(now - smoke_t) >= (smoke ? SMOKE_OFF_MS : SMOKE_ON_MS)) {
        smoke = !smoke;
        smoke_t = now;
    }
    smoke_seen_ms = now;

    uint16_t target = co2_rt != 0xFFFF ? co2_rt : (uint16_t)cfg(CFG_PROF(lv, PROF_CO2));
    bool outdoor = target == CO2_TARGET_OUTDOOR;
    if (outdoor)
        target = (uint16_t)cfg(CFG_CO2_OUTDOOR);
    if (target && smoke)
        target += (uint16_t)cfg(CFG_SMOKE_CO2); /* CO2 keeps its priority, but tolerates more */
    uint16_t ppm = control_j8_co2_ppm(); /* J8 pin 2 as CO2 sensor (0-10 V) replaces the SCD41 */
    if (!ppm)
        ppm = co2_ppm(now);
    if (!target || !ppm)
        pi_off(&pi_co2);
    else if (!co2_hold)
        pi_step(&pi_co2, dead((int32_t)ppm - target + curve()->aim, 100), CO2_KP, outdoor ? 0 : CO2_KI, integrate && !outdoor);
    else if (pi_co2.u < 0) { /* active, value held: start bumpless at the flow of the level (not at the minimum) */
        uint16_t f = lf[lv - 1];
        pi_co2.i = fmax > fmin ? clampu(((int32_t)(f < fmin ? fmin : f > fmax ? fmax : f) - fmin) * U_MAX / (fmax - fmin)) : 0;
        pi_co2.u = pi_co2.i;
    }

    uint16_t rh = 0;
    int16_t ti;
    bool rh_ok = sht45_at_place(SMAP_LOC_EXTRACT, &ti, &rh);
    if (control_j8_rh_c100(&rh)) { /* J8 pin 4 as humidity sensor (0-10 V) of the extract air; temperature from NTC T3 */
        ti = control_temp_c100(2);
        rh_ok = ti != PROTO_INVALID_I16;
    }
    /* What air exchange does to the humidity: compare the dew points of outdoor and extract air (user 10.12.2026:
     * outdoor air may bring too much or too little water). Outdoor drier -> more air dries; outdoor wetter -> more
     * air wets; about equal (within 1 K, leaving at 0.5 K) -> no effect, humidity left out. Without an SHT45 at T1
     * the outdoor air counts as drier (the usual case in the heating season). */
    int16_t to;
    uint16_t ro;
    if (!rh_ok)
        rh_ex = RH_EX_DRIES;
    else if (sht45_at_place(SMAP_LOC_OUTDOOR, &to, &ro)) {
        float d = dew_c(ti, rh) - dew_c(to, ro); /* > 0: outdoor air drier */
        if (d > 1.0f || (rh_ex == RH_EX_DRIES && d > 0.5f))
            rh_ex = RH_EX_DRIES;
        else if (d < -1.0f || (rh_ex == RH_EX_WETS && d < -0.5f))
            rh_ex = RH_EX_WETS;
        else
            rh_ex = RH_EX_NONE;
    } else
        rh_ex = RH_EX_DRIES;
    uint16_t rhmax = (uint16_t)cfg(CFG_PROF(lv, PROF_RH_MAX)), rhmin = (uint16_t)cfg(CFG_PROF(lv, PROF_RH_MIN));
    int32_t e_wet = ((int32_t)rh - (int32_t)rhmax * 100) / 100, e_dry = ((int32_t)rhmin * 100 - (int32_t)rh) / 100;
    bool use_max = rh_ok && rhmax && rh_ex != RH_EX_NONE, use_min = rh_ok && rhmin && rh_ex != RH_EX_NONE;
    bool dries = rh_ex == RH_EX_DRIES;
    /* pi_rh raises the flow (the side air exchange helps), pi_dry holds it down (the side it makes worse) */
    if (dries ? use_max : use_min)
        pi_step(&pi_rh, dead(dries ? e_wet : e_dry, 5), RH_KP, RH_KI, integrate);
    else
        pi_off(&pi_rh);
    if (dries ? use_min : use_max)
        pi_step(&pi_dry, dries ? e_dry : e_wet, RH_KP, RH_KI, integrate);
    else
        pi_off(&pi_dry);

    /* VOC / NOx index of the extract air (SGP41 at T3); an SGP41 outdoors (T1) with a raised index blocks them:
     * the outdoor air is not cleaner then */
    uint16_t voc = 0, nox = 0;
    bool g_ok = sgp41_at_place(SMAP_LOC_EXTRACT, &voc, &nox);
    if (sgp41_at_place(SMAP_LOC_OUTDOOR, &ov, &on))
        out_bad = ov > OUT_VOC_HIGH || on > OUT_NOX_HIGH || (out_bad && (ov > OUT_VOC_HIGH - 30 || on > OUT_NOX_HIGH - 10));
    else
        out_bad = false;
    uint16_t tvoc = (uint16_t)cfg(CFG_PROF(lv, PROF_VOC)), tnox = (uint16_t)cfg(CFG_PROF(lv, PROF_NOX));
    /* like CO2: with the fans stopped or just started the sensors see still air (10.12.2026: VOC index at T2 rose
     * from 100 to 170 within a minute after the fans stopped); the demand holds its value meanwhile */
    if (!g_ok || !tvoc || out_bad)
        pi_off(&pi_voc);
    else if (!co2_hold)
        pi_step(&pi_voc, dead((int32_t)voc - tvoc, 30), VOC_KP, VOC_KI, integrate);
    else if (pi_voc.u < 0)
        pi_voc.u = pi_voc.i = 0;
    if (!g_ok || !tnox || !nox || out_bad)
        pi_off(&pi_nox);
    else if (!co2_hold)
        pi_step(&pi_nox, dead((int32_t)nox - tnox, 10), NOX_KP, NOX_KI, integrate);
    else if (pi_nox.u < 0)
        pi_nox.u = pi_nox.i = 0;

    uint16_t flow;
    bool any = pi_co2.u >= 0 || pi_rh.u >= 0 || pi_dry.u >= 0 || pi_voc.u >= 0 || pi_nox.u >= 0;
    if (!any || (smoke && pi_co2.u < 0)) {
        uint16_t f = smoke ? fmin : lf[lv - 1];
        flow = f < fmin ? fmin : f > fmax ? fmax : f;
    } else {
        int32_t other = pi_rh.u > 0 ? pi_rh.u : 0;
        if (pi_voc.u > other)
            other = pi_voc.u;
        if (pi_nox.u > other)
            other = pi_nox.u;
        if (smoke)
            other = 0; /* humidity, VOC and NOx would only bring the smoke in */
        if (pi_dry.u >= 0 && other > U_MAX - pi_dry.u)
            other = U_MAX - pi_dry.u; /* the humidity on the wrong side holds the flow down */
        int32_t u = pi_co2.u > other ? pi_co2.u : other;
        flow = (uint16_t)(fmin + ((int32_t)(fmax - fmin) * u + U_MAX / 2) / U_MAX);
    }

    rep.flags = (uint8_t)(DEMAND_F_ACTIVE | (co2_hold && pi_co2.u >= 0 ? DEMAND_F_CO2_HOLD : 0) | (rh_ex == RH_EX_WETS ? DEMAND_F_RH_WET : rh_ex == RH_EX_NONE ? DEMAND_F_RH_NONE : 0) |
                          (out_bad ? DEMAND_F_OUT_BAD : 0) | (pa_lim ? DEMAND_F_PA_LIMIT : 0) | (smoke ? DEMAND_F_SMOKE : 0));
    rep.level = lv;
    rep.flow_min = fmin;
    rep.flow_max = fmax;
    rep.flow = flow;
    rep.co2 = pct(&pi_co2);
    rep.rh = pct(&pi_rh);
    rep.voc = pct(&pi_voc);
    rep.nox = pct(&pi_nox);
    rep.dry = pi_dry.u < 0 ? 0xFF : (uint8_t)((U_MAX - pi_dry.u + 50) / 100);
    rep.rh_c100 = rh_ok ? rh : 0xFFFF;
    return flow;
}

void demand_report(void)
{
    if (cfg(CFG_DEMAND))
        proto_send(MSG_DEMAND, &rep, sizeof rep);
}
