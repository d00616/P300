/*
 * CO2: software baseline correction and demand level (portable, AVR and host tests).
 *
 * The SCD41 runs with its automatic self-calibration (ASC) switched off: ASC assumes that the sensor sees about
 * 400 ppm once a week (Sensirion SCD4x datasheet v1.5, section 3.7), which extract air of an occupied home does not
 * guarantee. Instead the firmware estimates the outdoor level from the readings itself and corrects the raw value by
 * an offset (docs of the notes repository: sensoren.md, "CO2-Kalibrierung", items 2 and 7):
 *
 *  - 10 min means of the readings (only while the unit ventilates).
 *  - Per day: lowest 10 min mean, and the mean of all outdoor estimates from decay curves. When nobody is at home the
 *    level falls exponentially towards the outdoor level, C(t) = C_out + (C0 - C_out) e^(-t/tau). Three means at
 *    equal distance (0, 60, 120 min) give C_out = C2 - d2^2 / (d1 - d2) with d1 = C0 - C1, d2 = C1 - C2, without the
 *    home having to be flushed completely.
 *  - Baseline over the last CO2_DAYS stored days: the median of the decay estimates if there are at least 3 and it
 *    lies plausibly below the lowest minimum, otherwise the lowest daily minimum.
 *  - Offset = outdoor (setting) + home_delta - baseline, changed by at most CO2_STEP_PPM per day, limited to
 *    +-CO2_MAX_OFFSET. home_delta is 0 until the first forced recalibration (FRC); an FRC records how far the
 *    baseline of this home lies above the outdoor level, so that afterwards only drift is corrected.
 *
 * Everything in ppm. The persistent part (co2_persist) is stored by the caller (AVR EEPROM, once a day).
 */
#ifndef CO2_BASELINE_H
#define CO2_BASELINE_H

#include <stdbool.h>
#include <stdint.h>

#define CO2_DAYS 14
#define CO2_NONE 0xFFFFu
#define CO2_MEAN_S 600u        /* length of a mean */
#define CO2_DECAY_STEP 6u      /* means between the three points of the decay estimate (60 min) */
#define CO2_DAY_MIN_MEANS 36u  /* a day counts with at least 6 h of means */
#define CO2_MIN_DAYS 3u        /* no correction before this many days */
#define CO2_STEP_PPM 50        /* largest change of the offset per day */
#define CO2_MAX_OFFSET 400     /* limit of the offset (sensor accuracy: +-(50 ppm + 5 %), datasheet v1.5 table 1) */
#define CO2_HOME_PENDING INT16_MIN

typedef struct __attribute__((packed)) {
    uint8_t serial[6];          /* SCD41 serial number (get_serial_number), big endian */
    int16_t offset;             /* applied correction */
    int16_t home_delta;         /* baseline - outdoor at the last FRC; 0 = never; CO2_HOME_PENDING = set from the next
                                 * baseline (FRC done before CO2_MIN_DAYS of data) */
    uint16_t last_day;          /* day number of the newest entry (days since 1970, local), 0 = unknown (no RTC) */
    uint8_t head, count;        /* ring: next index, number of valid days */
    uint16_t min[CO2_DAYS];     /* lowest 10 min mean of the day (raw ppm) */
    uint16_t decay[CO2_DAYS];   /* mean decay estimate of the day, CO2_NONE = none */
} co2_persist;

enum co2_bl_source { CO2_SRC_NONE = 0, CO2_SRC_MIN = 1, CO2_SRC_DECAY = 2 };

typedef struct {
    co2_persist p;
    /* running 10 min mean */
    uint32_t sum, win_start_s;
    uint16_t n;
    uint8_t win_level;          /* level during the window, 0xFF = changed */
    bool win_open;
    /* last means for the decay estimate */
    uint16_t m[2 * CO2_DECAY_STEP + 1];
    uint8_t m_level[2 * CO2_DECAY_STEP + 1];
    uint8_t m_n;
    /* today */
    uint16_t day_min;
    uint16_t day_means;
    uint32_t dec_sum;
    uint16_t dec_n;
} co2_bl;

void co2_bl_init(co2_bl *s);                         /* empty history (new sensor) */
void co2_bl_restart(co2_bl *s);                      /* after loading p: clears the running values only */
/* One reading. level: active fan level (0 = no ventilation, sample ignored). */
void co2_bl_sample(co2_bl *s, uint16_t raw, uint32_t now_s, uint8_t level);
/* End of a day: stores the day (if it has enough means) and steps the offset. true = p changed (store it). */
bool co2_bl_end_day(co2_bl *s, uint16_t day, uint16_t outdoor);
uint16_t co2_bl_baseline(const co2_bl *s, uint8_t *source); /* CO2_NONE if fewer than CO2_MIN_DAYS */
uint16_t co2_bl_apply(const co2_bl *s, uint16_t raw);
/* Forced recalibration done: the sensor reads 'correction' ppm differently from now on (FRC correction of the
 * datasheet, new = old + correction). Shifts the history and records home_delta; offset becomes 0. */
void co2_bl_frc(co2_bl *s, int16_t correction, uint16_t outdoor);
/* last decay estimate of today, CO2_NONE if none (for reporting) */
uint16_t co2_bl_today_decay(const co2_bl *s);

/*
 * CO2 source estimate (17.11.2026; the flow itself comes from the demand mode since 10.12.2026).
 * The home as one mixed volume V: V dC/dt = G - Q (C - C_out). From the extract value C and the exhaust flow Q the
 * CO2 source is estimated as G = Q (C - C_out) + V dC/dt, with minute means over CO2_DEM_WIN_MIN and a low-pass of
 * CO2_DEM_TAU_MIN. The term V dC/dt keeps the estimate right while the flow changes: without it a higher flow looks
 * like a larger source until the home has settled (V/Q, 2-3 h), and the flow would run away.
 * The exhaust flow that holds a limit L in steady state: Q = G k / (L - C_out). k = 1 for the mixed home; for the
 * worst bedroom at night k = Q_exhaust / Q_room (all CO2 assumed to come from that room, i.e. everybody sleeps).
 * Units: ppm, m3/h, G in ppm m3/h (1 l/h CO2 = 1000 ppm m3/h).
 */
#define CO2_DEM_WIN_MIN 10u   /* window of the slope dC/dt, minutes */
#define CO2_DEM_TAU_MIN 10u   /* low-pass of G, minutes */
typedef struct {
    uint32_t sum, qsum, min_start_s;
    uint8_t n;
    bool open;
    uint16_t c[CO2_DEM_WIN_MIN + 1u], q[CO2_DEM_WIN_MIN + 1u]; /* minute means, oldest first */
    uint8_t cnt;
    float g;                    /* filtered source, ppm m3/h; < 0 = not yet */
} co2_demand;
void co2_demand_init(co2_demand *d);
/* one reading (corrected ppm); q = current exhaust flow, 0 = fans off (the estimate starts again) */
void co2_demand_sample(co2_demand *d, uint16_t ppm, uint16_t q, uint32_t now_s, uint16_t outdoor, uint16_t vol_m3);
/* one minute step of the automatic flow towards 'want': faster up than down (quiet, no hunting) */
#define CO2_RAMP_UP 20u        /* m3/h per minute */
#define CO2_RAMP_DOWN 5u
uint16_t co2_ramp(uint16_t cur, uint16_t want);

#endif
