/*
 * NTC T1-T4: resistance table from the Pluggit manual (Betriebs- und Installationsanleitung AP300/AP450, p. 23,
 * table copied into docs/neue-steuerung.md). Circuit: 2k7 0.1 % from +3V3 to the ADC node, NTC to GND,
 * so the ratio U/VDD = R_ntc / (R_ntc + 2700) and the ADC reading is ratiometric (independent of VDD).
 * Between table points: linear in ln(R). Outside the table: Beta extrapolation with B = 3845 K
 * (fitted from 8790 Ohm at 0 degC and 2700 Ohm at 25 degC; matches the -20 degC point within 3 %).
 */
#include <math.h>
#include <stdint.h>

#include "ntc.h"
#include "protocol.h"

static const int8_t TABLE_C[] = {-20, -15, -10, -5, 0, 5, 10, 15, 20, 25, 30, 35};
static const float TABLE_OHM[] = {26020, 19580, 14860, 11380, 8790, 6842, 5366, 4239, 3372, 2700, 2176, 1764};
#define TABLE_N 12
#define BETA 3845.0f
#define PULLUP 2700.0f

static float beta_temp(float r, float r_ref, float t_ref_c)
{
    float inv = 1.0f / (t_ref_c + 273.15f) + logf(r / r_ref) / BETA;
    return 1.0f / inv - 273.15f;
}

int16_t ntc_ratio_to_c100(uint16_t ratio)
{
    if (ratio > 64500u || ratio < 1300u) /* open: R > ~170 kOhm (< -50 degC), short: R < ~55 Ohm (> 120 degC) */
        return PROTO_INVALID_I16;
    float x = (float)ratio / 65535.0f;
    float r = PULLUP * x / (1.0f - x);
    float t;
    if (r >= TABLE_OHM[0]) {
        t = beta_temp(r, TABLE_OHM[0], TABLE_C[0]);
    } else if (r <= TABLE_OHM[TABLE_N - 1]) {
        t = beta_temp(r, TABLE_OHM[TABLE_N - 1], TABLE_C[TABLE_N - 1]);
    } else {
        uint8_t i = 0;
        while (r < TABLE_OHM[i + 1])
            i++;
        float f = logf(TABLE_OHM[i] / r) / logf(TABLE_OHM[i] / TABLE_OHM[i + 1]);
        t = TABLE_C[i] + f * (float)(TABLE_C[i + 1] - TABLE_C[i]);
    }
    return (int16_t)lroundf(t * 100.0f);
}
