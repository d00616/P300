/* ADC0: 12 bit, reference VDD, 16x accumulation per conversion, channels in round robin, IIR filter per channel.
 * About once a second the die temperature (datasheet AVR DA, ADC temperature measurement): internal 2.048 V
 * reference, sampling >= 28 us, one conversion thrown away after each reference change, then back to VDD. */
#include "analog.h"

#include <avr/io.h>

/* Channel -> pin; pin map: board.h (enum adc_channel) and hardware/mainboard.py (AVR dict of U7) */
static const uint8_t MUX[ADC_CH_COUNT] = {
    [ADC_CH_T1] = ADC_MUXPOS_AIN11_gc, /* PE3 */
    [ADC_CH_T2] = ADC_MUXPOS_AIN10_gc, /* PE2 */
    [ADC_CH_T3] = ADC_MUXPOS_AIN9_gc,  /* PE1 */
    [ADC_CH_T4] = ADC_MUXPOS_AIN8_gc,  /* PE0 */
    [ADC_CH_VOL] = ADC_MUXPOS_AIN3_gc, /* PD3 */
    [ADC_CH_RH] = ADC_MUXPOS_AIN4_gc,  /* PD4 */
    [ADC_CH_AQ] = ADC_MUXPOS_AIN5_gc,  /* PD5 */
    [ADC_CH_P1] = ADC_MUXPOS_AIN1_gc,  /* PD1 */
    [ADC_CH_P2] = ADC_MUXPOS_AIN2_gc,  /* PD2 */
    [ADC_CH_IO] = ADC_MUXPOS_AIN0_gc,  /* PD0 */
};

static uint32_t filt[ADC_CH_COUNT]; /* ratio << 8 (0..65535 << 8) */
static uint8_t samples[ADC_CH_COUNT];
static uint8_t cur;
static bool io_enabled;
static uint16_t conv_count;
static uint8_t tphase;                         /* 0 round robin, 1 settle, 2 measure, 3 settle back */
static int16_t mcu_c10 = (int16_t)0x8000;       /* PROTO_INVALID_I16 until measured */
#define SAMPCTRL_NTC 8
#define SAMPCTRL_TEMP 48                        /* (48 + 2) / 1.5 MHz = 33 us >= 28 us */

void analog_init(void)
{
    VREF.ADC0REF = VREF_REFSEL_VDD_gc;
    ADC0.CTRLB = ADC_SAMPNUM_ACC16_gc;
    ADC0.CTRLC = ADC_PRESC_DIV16_gc;  /* 24 MHz / 16 = 1.5 MHz (max. 2 MHz at 12 bit) */
    ADC0.CTRLD = ADC_INITDLY_DLY64_gc; /* >= 25 us after a reference change (temperature sensor) */
    ADC0.SAMPCTRL = SAMPCTRL_NTC;                /* longer sampling: source impedance up to ~10k (NTC divider, 1k series) */
    ADC0.CTRLA = ADC_RESSEL_12BIT_gc | ADC_ENABLE_bm;
    cur = 0;
    ADC0.MUXPOS = MUX[cur];
    ADC0.COMMAND = ADC_STCONV_bm;
}

static uint8_t next_channel(uint8_t ch)
{
    ch++;
    if (ch == ADC_CH_IO && !io_enabled)
        ch++;
    return ch >= ADC_CH_COUNT ? 0 : ch;
}

void analog_task(void)
{
    if (!(ADC0.INTFLAGS & ADC_RESRDY_bm))
        return;
    uint16_t acc = ADC0.RES; /* 16 x 12 bit = 0..65520, clears RESRDY */
    if (tphase) {
        if (tphase == 2) {
            /* datasheet formula: T[K] = (TEMPSENSE1 - result) * TEMPSENSE0 / 4096, result of one 12-bit conversion */
            int32_t d = (int32_t)SIGROW.TEMPSENSE1 - (int32_t)((acc + 8u) / 16u);
            int32_t k10 = (d * (int32_t)SIGROW.TEMPSENSE0 * 10 + 2048) / 4096;
            mcu_c10 = (int16_t)(k10 - 2732);
            VREF.ADC0REF = VREF_REFSEL_VDD_gc;
            ADC0.SAMPCTRL = SAMPCTRL_NTC;
            ADC0.MUXPOS = MUX[cur];
        }
        tphase = tphase == 3 ? 0 : (uint8_t)(tphase + 1);
        ADC0.COMMAND = ADC_STCONV_bm;
        return;
    }
    uint32_t ratio = ((uint32_t)acc * 65535u) / 65520u;
    if (samples[cur] < 255)
        samples[cur]++;
    if (samples[cur] <= 2)
        filt[cur] = ratio << 8; /* start value */
    else
        filt[cur] = (uint32_t)((int32_t)filt[cur] + (((int32_t)(ratio << 8) - (int32_t)filt[cur]) >> 3)); /* IIR, ~8 conversions (~ 80 ms per channel) */
    cur = next_channel(cur);
    if (++conv_count >= 4096u) { /* ~1 s */
        conv_count = 0;
        tphase = 1;
        VREF.ADC0REF = VREF_REFSEL_2V048_gc;
        ADC0.SAMPCTRL = SAMPCTRL_TEMP;
        ADC0.MUXPOS = ADC_MUXPOS_TEMPSENSE_gc;
    } else {
        ADC0.MUXPOS = MUX[cur];
    }
    ADC0.COMMAND = ADC_STCONV_bm;
}

int16_t analog_mcu_c10(void) { return mcu_c10; }

uint16_t analog_ratio(uint8_t ch) { return (uint16_t)(filt[ch] >> 8); }

uint16_t analog_pin_mv(uint8_t ch) { return (uint16_t)(((uint32_t)analog_ratio(ch) * VDD_MV) / 65535u); }

bool analog_ready(void)
{
    for (uint8_t i = 0; i < ADC_CH_IO; i++)
        if (samples[i] < 8)
            return false;
    return true;
}

void analog_enable_io(bool on)
{
    io_enabled = on;
    samples[ADC_CH_IO] = 0;
}

void dac_init(void)
{
    VREF.DAC0REF = VREF_REFSEL_VDD_gc;
    DAC0.DATA = 0;
    DAC0.CTRLA = DAC_OUTEN_bm | DAC_ENABLE_bm;
}

void dac_set_out_mv(uint16_t mv)
{
    /* Output stage: LM321 non-inverting, gain 1 + 20k/10k = 3 (R71/R72) -> 3.3 V DAC full scale = 9.9 V */
    if (mv > 9900)
        mv = 9900;
    uint32_t code = ((uint32_t)mv * 1023u) / (3u * VDD_MV);
    if (code > 1023)
        code = 1023;
    DAC0.DATA = (uint16_t)(code << 6); /* 10 bit left adjusted */
}
