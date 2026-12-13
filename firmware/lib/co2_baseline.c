/* CO2 baseline correction and demand level, see co2_baseline.h */
#include "co2_baseline.h"

#include <string.h>

#define NM (2u * CO2_DECAY_STEP + 1u)

void co2_bl_restart(co2_bl *s)
{
    s->sum = 0;
    s->n = 0;
    s->win_open = false;
    s->m_n = 0;
    s->day_min = CO2_NONE;
    s->day_means = 0;
    s->dec_sum = 0;
    s->dec_n = 0;
}

void co2_bl_init(co2_bl *s)
{
    memset(&s->p, 0, sizeof s->p);
    for (uint8_t i = 0; i < CO2_DAYS; i++)
        s->p.min[i] = s->p.decay[i] = CO2_NONE;
    co2_bl_restart(s);
}

/* decay estimate from the last NM means, CO2_NONE if the curve does not fit */
static uint16_t decay_estimate(const co2_bl *s)
{
    if (s->m_n < NM)
        return CO2_NONE;
    for (uint8_t i = 0; i < NM; i++) {
        if (s->m_level[i] != s->m_level[0] || s->m_level[0] == 0xFF) /* constant flow over the whole curve */
            return CO2_NONE;
        if (i && s->m[i] > s->m[i - 1] + 5u) /* falling (5 ppm noise allowed) */
            return CO2_NONE;
    }
    int32_t c0 = s->m[0], c1 = s->m[CO2_DECAY_STEP], c2 = s->m[NM - 1];
    int32_t d1 = c0 - c1, d2 = c1 - c2;
    /* clear signal, and a decay ratio d2/d1 between 0.15 and 0.85 (else noise or no exponential) */
    if (d1 < 60 || d2 < 10 || d2 * 100 < d1 * 15 || d2 * 100 > d1 * 85)
        return CO2_NONE;
    int32_t e = c2 - d2 * d2 / (d1 - d2);
    if (e < 300 || e > c2)
        return CO2_NONE;
    return (uint16_t)e;
}

static void close_mean(co2_bl *s)
{
    if (s->n < 30u || s->win_level == 0xFF) { /* too few readings (normally 120 at 5 s) or the level changed */
        s->m_n = 0;
        return;
    }
    uint16_t mean = (uint16_t)(s->sum / s->n);
    if (s->m_n == NM) {
        memmove(&s->m[0], &s->m[1], (NM - 1u) * sizeof s->m[0]);
        memmove(&s->m_level[0], &s->m_level[1], NM - 1u);
        s->m_n--;
    }
    s->m[s->m_n] = mean;
    s->m_level[s->m_n] = s->win_level;
    s->m_n++;
    if (mean < s->day_min)
        s->day_min = mean;
    s->day_means++;
    uint16_t e = decay_estimate(s);
    if (e != CO2_NONE) {
        s->dec_sum += e;
        s->dec_n++;
    }
}

void co2_bl_sample(co2_bl *s, uint16_t raw, uint32_t now_s, uint8_t level)
{
    if (s->win_open && (uint32_t)(now_s - s->win_start_s) >= CO2_MEAN_S) {
        close_mean(s);
        s->win_open = false;
        if ((uint32_t)(now_s - s->win_start_s) >= 2u * CO2_MEAN_S) /* gap: no continuous curve */
            s->m_n = 0;
    }
    if (!level || raw == 0 || raw >= 40000u) { /* no ventilation, or outside the sensor range */
        if (s->win_open)
            s->win_level = 0xFF;
        return;
    }
    if (!s->win_open) {
        s->win_open = true;
        s->win_start_s = now_s;
        s->sum = 0;
        s->n = 0;
        s->win_level = level;
    } else if (level != s->win_level) {
        s->win_level = 0xFF;
    }
    s->sum += raw;
    s->n++;
}

uint16_t co2_bl_today_decay(const co2_bl *s) { return s->dec_n ? (uint16_t)(s->dec_sum / s->dec_n) : CO2_NONE; }

uint16_t co2_bl_baseline(const co2_bl *s, uint8_t *source)
{
    uint16_t lo = CO2_NONE, dec[CO2_DAYS];
    uint8_t nd = 0;
    if (source)
        *source = CO2_SRC_NONE;
    if (s->p.count < CO2_MIN_DAYS)
        return CO2_NONE;
    for (uint8_t i = 0; i < CO2_DAYS; i++) {
        if (s->p.min[i] < lo)
            lo = s->p.min[i];
        if (s->p.decay[i] != CO2_NONE) { /* insertion sort */
            uint8_t j = nd++;
            while (j && dec[j - 1] > s->p.decay[i]) {
                dec[j] = dec[j - 1];
                j--;
            }
            dec[j] = s->p.decay[i];
        }
    }
    if (lo == CO2_NONE)
        return CO2_NONE;
    if (nd >= 3) {
        uint16_t med = (nd & 1u) ? dec[nd / 2u] : (uint16_t)((dec[nd / 2u - 1u] + dec[nd / 2u]) / 2u);
        if (med <= lo && med + 150u >= lo) {
            if (source)
                *source = CO2_SRC_DECAY;
            return med;
        }
    }
    if (source)
        *source = CO2_SRC_MIN;
    return lo;
}

bool co2_bl_end_day(co2_bl *s, uint16_t day, uint16_t outdoor)
{
    bool stored = false;
    if (s->day_means >= CO2_DAY_MIN_MEANS && s->day_min != CO2_NONE) {
        s->p.min[s->p.head] = s->day_min;
        s->p.decay[s->p.head] = co2_bl_today_decay(s);
        s->p.head = (uint8_t)((s->p.head + 1u) % CO2_DAYS);
        if (s->p.count < CO2_DAYS)
            s->p.count++;
        s->p.last_day = day;
        stored = true;
    }
    s->day_min = CO2_NONE;
    s->day_means = 0;
    s->dec_sum = 0;
    s->dec_n = 0;
    uint16_t b = co2_bl_baseline(s, 0);
    if (b == CO2_NONE)
        return stored;
    if (s->p.home_delta == CO2_HOME_PENDING) { /* first baseline after an FRC: this is the "correct" state */
        s->p.home_delta = (int16_t)((int32_t)b - outdoor);
        return true;
    }
    int32_t want = (int32_t)outdoor + s->p.home_delta - b;
    if (want > CO2_MAX_OFFSET)
        want = CO2_MAX_OFFSET;
    if (want < -CO2_MAX_OFFSET)
        want = -CO2_MAX_OFFSET;
    int32_t o = s->p.offset;
    if (want > o + CO2_STEP_PPM)
        o += CO2_STEP_PPM;
    else if (want < o - CO2_STEP_PPM)
        o -= CO2_STEP_PPM;
    else
        o = want;
    if (o != s->p.offset) {
        s->p.offset = (int16_t)o;
        stored = true;
    }
    return stored;
}

uint16_t co2_bl_apply(const co2_bl *s, uint16_t raw)
{
    int32_t v = (int32_t)raw + s->p.offset;
    return v < 0 ? 0 : v > 40000 ? 40000u : (uint16_t)v;
}

static uint16_t shift(uint16_t v, int16_t c)
{
    if (v == CO2_NONE)
        return v;
    int32_t r = (int32_t)v + c;
    return r < 1 ? 1u : r > 40000 ? 40000u : (uint16_t)r;
}

void co2_bl_frc(co2_bl *s, int16_t correction, uint16_t outdoor)
{
    for (uint8_t i = 0; i < CO2_DAYS; i++) {
        s->p.min[i] = shift(s->p.min[i], correction);
        s->p.decay[i] = shift(s->p.decay[i], correction);
    }
    for (uint8_t i = 0; i < s->m_n; i++)
        s->m[i] = shift(s->m[i], correction);
    s->day_min = shift(s->day_min, correction);
    if (s->dec_n)
        s->dec_sum = (uint32_t)((int32_t)s->dec_sum + (int32_t)correction * s->dec_n);
    s->sum = (uint32_t)((int32_t)s->sum + (int32_t)correction * s->n);
    s->p.offset = 0;
    uint16_t b = co2_bl_baseline(s, 0);
    s->p.home_delta = b == CO2_NONE ? CO2_HOME_PENDING : (int16_t)((int32_t)b - outdoor);
}

void co2_demand_init(co2_demand *d)
{
    memset(d, 0, sizeof *d);
    d->g = -1.0f;
}

void co2_demand_sample(co2_demand *d, uint16_t ppm, uint16_t q, uint32_t now_s, uint16_t outdoor, uint16_t vol_m3)
{
    if (!q || !ppm || ppm >= 40000u) { /* fans off or reading invalid: the mass balance does not hold */
        d->open = false;
        d->cnt = 0;
        return;
    }
    if (d->open && (uint32_t)(now_s - d->min_start_s) >= 60u) {
        bool gap = (uint32_t)(now_s - d->min_start_s) >= 120u;
        if (d->n >= 6u && !gap) { /* normally 12 readings per minute */
            if (d->cnt == CO2_DEM_WIN_MIN + 1u) {
                memmove(&d->c[0], &d->c[1], CO2_DEM_WIN_MIN * sizeof d->c[0]);
                memmove(&d->q[0], &d->q[1], CO2_DEM_WIN_MIN * sizeof d->q[0]);
                d->cnt--;
            }
            d->c[d->cnt] = (uint16_t)(d->sum / d->n);
            d->q[d->cnt] = (uint16_t)(d->qsum / d->n);
            d->cnt++;
            if (d->cnt == CO2_DEM_WIN_MIN + 1u) {
                float flux = 0; /* mean Q (C - C_out) over the window */
                for (uint8_t i = 0; i <= CO2_DEM_WIN_MIN; i++)
                    flux += (float)d->q[i] * ((float)d->c[i] - (float)outdoor);
                flux /= (float)(CO2_DEM_WIN_MIN + 1u);
                float slope = ((float)d->c[CO2_DEM_WIN_MIN] - (float)d->c[0]) * (60.0f / CO2_DEM_WIN_MIN); /* ppm/h */
                float g = flux + (float)vol_m3 * slope;
                if (g < 0)
                    g = 0;
                d->g = d->g < 0 ? g : d->g + (g - d->g) / (float)CO2_DEM_TAU_MIN;
            }
        } else {
            d->cnt = 0;
        }
        d->open = false;
    }
    if (!d->open) {
        d->open = true;
        d->min_start_s = now_s;
        d->sum = d->qsum = 0;
        d->n = 0;
    }
    if (d->n < 255u) {
        d->sum += ppm;
        d->qsum += q;
        d->n++;
    }
}

uint16_t co2_ramp(uint16_t cur, uint16_t want)
{
    if (want > cur)
        return (unsigned)(want - cur) > CO2_RAMP_UP ? (uint16_t)(cur + CO2_RAMP_UP) : want;
    return (unsigned)(cur - want) > CO2_RAMP_DOWN ? (uint16_t)(cur - CO2_RAMP_DOWN) : want;
}
