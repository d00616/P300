/*
 * Host tests of the portable library. Frames from the bus captures (remote control <-> original
 * mainboard) wherever they contain no personal data; the radio address is replaced by 0x12/0x34.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "co2_baseline.h"
#include "crc.h"
#include "modbus_rtu.h"
#include "ntc.h"
#include "proto.h"
#include "avr_image.h"
#include "updi.h"
#include "p300_gateway.h"
#include "p300_import.h"
#include "p300_level.h"
#include "p300_regs.h"
#include "p300_remote.h"
#include "sensirion_gas_index_algorithm.h"

static int failures;
#define CHECK(cond)                                                                                                 \
    do {                                                                                                            \
        if (!(cond)) {                                                                                              \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                                                  \
            failures++;                                                                                             \
        }                                                                                                           \
    } while (0)

void app_handle_command(unsigned char type, unsigned char seq, const unsigned char *pl, unsigned char len)
{
    (void)type, (void)seq, (void)pl, (void)len;
}

/* ---------------------------------------------------------------- CO2 baseline and demand */
/* Home with tau = 2 h; the sensor reads 45 ppm low (outdoor 425 -> raw 380). Occupied 17-8 h (level towards
 * 1000 ppm raw), away 8-17 h (exponential decay). One reading every 5 s at level 2. */
static void co2_sim_days(co2_bl *s, int days, double *c, uint32_t *t, uint16_t out_raw, bool decay_days)
{
    const double tau = 7200.0, g = (1000.0 - out_raw) / tau;
    for (int d = 0; d < days; d++) {
        for (int i = 0; i < 17280; i++) {
            double h = (i * 5.0) / 3600.0;
            bool home = !decay_days || h < 8.0 || h >= 17.0;
            *c += 5.0 * ((out_raw - *c) / tau + (home ? g : 0.0));
            co2_bl_sample(s, (uint16_t)(*c + 0.5), *t, 2);
            *t += 5;
        }
        co2_bl_end_day(s, (uint16_t)(20000 + d), 425);
    }
}

/* source estimate: mixed home of vol m3 (outdoor 425 ppm), source g (ppm m3/h), exhaust flow q changing from q1 to q2
 * after 3 h; a reading every 5 s. Returns the estimate after 'hours'. */
static float co2_src_sim(double vol, double g, uint16_t q1, uint16_t q2, int hours)
{
    co2_demand d;
    co2_demand_init(&d);
    double c = 600;
    for (uint32_t t = 0; t < (uint32_t)hours * 3600u; t += 5u) {
        uint16_t q = t < 3 * 3600u ? q1 : q2;
        c += 5.0 / 3600.0 * (g - q * (c - 425)) / vol;
        co2_demand_sample(&d, (uint16_t)(c + 0.5), q, t, 425, (uint16_t)vol);
    }
    return d.g;
}

static void test_co2(void)
{
    co2_bl s;
    co2_bl_init(&s);
    double c = 900.0;
    uint32_t t = 1000;
    uint8_t src;
    co2_sim_days(&s, 2, &c, &t, 380, true);
    CHECK(s.p.count == 2 && co2_bl_baseline(&s, &src) == CO2_NONE && s.p.offset == 0); /* fewer than 3 days */
    co2_sim_days(&s, 12, &c, &t, 380, true);
    uint16_t b = co2_bl_baseline(&s, &src);
    CHECK(s.p.count == CO2_DAYS && src == CO2_SRC_DECAY);
    CHECK(b >= 375 && b <= 385);                          /* decay estimate hits the raw outdoor level */
    CHECK(s.p.offset >= 40 && s.p.offset <= 50);          /* 425 - 380 */
    CHECK(co2_bl_apply(&s, 1000) == 1000 + s.p.offset);
    printf("co2: baseline %u ppm (decay), offset %d ppm\n", b, s.p.offset);

    /* without days away the decay never reaches the outdoor level: minimum, offset limited per day */
    co2_bl m;
    co2_bl_init(&m);
    c = 900.0;
    co2_sim_days(&m, 4, &c, &t, 380, false);
    CHECK(co2_bl_baseline(&m, &src) != CO2_NONE && src == CO2_SRC_MIN);
    CHECK(m.p.offset <= 0 && m.p.offset >= -2 * CO2_STEP_PPM); /* steady 1000 ppm raw: minimum far above outdoor */

    /* FRC: the sensor now reads +45; history shifted, offset 0, home_delta keeps today's relation */
    co2_bl_frc(&s, 45, 425);
    CHECK(s.p.offset == 0);
    b = co2_bl_baseline(&s, &src);
    CHECK(b >= 420 && b <= 430 && s.p.home_delta == (int16_t)(b - 425));
    co2_sim_days(&s, 3, &c, &t, 425, true); /* correct sensor: offset stays near 0 */
    CHECK(s.p.offset >= -5 && s.p.offset <= 5);
    co2_bl f;
    co2_bl_init(&f);
    co2_bl_frc(&f, 10, 425);
    CHECK(f.p.home_delta == CO2_HOME_PENDING);
    co2_sim_days(&f, 3, &c, &t, 425, true);
    CHECK(f.p.home_delta != CO2_HOME_PENDING && f.p.offset == 0);

    /* no ventilation (level 0): nothing stored */
    co2_bl z;
    co2_bl_init(&z);
    for (int i = 0; i < 17280; i++)
        co2_bl_sample(&z, 600, (uint32_t)i * 5u, 0);
    CHECK(!co2_bl_end_day(&z, 1, 425) && z.p.count == 0);

    /* CO2 source estimate (6 people awake, 6 x 20 l/h), also right while the flow changes (V dC/dt term) */
    float g = co2_src_sim(375, 120000, 140, 250, 6);
    printf("  source estimate: %.0f ppm m3/h (true 120000)\n", (double)g);
    CHECK(g > 110000 && g < 130000);
    CHECK(co2_ramp(100, 200) == 120 && co2_ramp(200, 100) == 195 && co2_ramp(100, 103) == 103);
}

/* ---------------------------------------------------------------- CRCs, XIAO frames, NTC */
static uint16_t ratio_for_ohm(double r) { return (uint16_t)(65535.0 * r / (r + 2700.0) + 0.5); }

static void test_basics(void)
{
    CHECK(crc16_ccitt(0xFFFF, (const uint8_t *)"123456789", 9) == 0x29B1);
    CHECK(crc16_modbus((const uint8_t *)"123456789", 9) == 0x4B37);
    uint8_t be[2] = {0xBE, 0xEF};
    CHECK(crc8_sensirion(be, 2) == 0x92);

    /* frame round trip, with garbage in front */
    uint8_t frame[PROTO_MAX_PAYLOAD + 6];
    cmd_set_level lv = {3, 120};
    uint16_t n = proto_build(frame, CMD_SET_LEVEL, 7, &lv, sizeof lv);
    CHECK(n == sizeof lv + 6);
    proto_parser p;
    memset(&p, 0, sizeof p);
    int got = 0;
    uint8_t junk[] = {0x00, 0xA5, 0xFF, 0x13};
    uint32_t t = 0;
    for (unsigned i = 0; i < sizeof junk; i++)
        got += proto_parse_byte(&p, junk[i], t);
    t += 10; /* > inter-byte timeout: the parser drops the partial junk frame */
    for (unsigned i = 0; i < n; i++)
        got += proto_parse_byte(&p, frame[i], t);
    CHECK(got == 1);
    CHECK(p.type == CMD_SET_LEVEL && p.seq == 7 && p.len == sizeof lv);
    cmd_set_level back;
    memcpy(&back, p.payload, sizeof back);
    CHECK(back.level == 3 && back.duration_min == 120);
    frame[n - 1] ^= 0x01; /* corrupted CRC is rejected */
    got = 0;
    for (unsigned i = 0; i < n; i++)
        got += proto_parse_byte(&p, frame[i], t);
    CHECK(got == 0 && p.crc_errors == 1);

    CHECK(sizeof(msg_status) <= PROTO_MAX_PAYLOAD);
    CHECK(sizeof(node_sps30) + 2 <= PROTO_MAX_PAYLOAD);
    CHECK(sizeof(cmd_p300_write) <= PROTO_MAX_PAYLOAD && sizeof(msg_p300_regs) <= PROTO_MAX_PAYLOAD);

    /* NTC: table points of the Pluggit manual p. 23 must come out exactly (+-0.05 K) */
    const double ohm[] = {26020, 19580, 14860, 11380, 8790, 6842, 5366, 4239, 3372, 2700, 2176, 1764};
    for (int i = 0; i < 12; i++) {
        int16_t c = ntc_ratio_to_c100(ratio_for_ohm(ohm[i]));
        int expect = (-20 + 5 * i) * 100;
        if (abs(c - expect) > 5)
            printf("NTC %d Ohm: %d (expected %d)\n", (int)ohm[i], c, expect);
        CHECK(abs(c - expect) <= 5);
    }
    CHECK(ntc_ratio_to_c100(65535) == PROTO_INVALID_I16); /* open */
    CHECK(ntc_ratio_to_c100(0) == PROTO_INVALID_I16);     /* short */
    int16_t hot = ntc_ratio_to_c100(ratio_for_ohm(1300)); /* beyond the table: extrapolated, ~ 43 degC */
    CHECK(hot > 4000 && hot < 4600);
}

/* ---------------------------------------------------------------- slave fixture: image of the original */
static uint8_t image[0x280];
static uint16_t last_addr;
static uint8_t last_vals[16], last_n;

static int16_t img_read(void *ctx, uint16_t a)
{
    (void)ctx;
    return a < sizeof image ? image[a] : -1;
}

static uint8_t img_write(void *ctx, uint16_t a, const uint8_t *v, uint8_t n)
{
    (void)ctx;
    if (a + n > sizeof image)
        return MB_EX_ADDRESS;
    if (a <= P300_REG_SERVICE_TEST && a + n > P300_REG_SERVICE_TEST)
        return MB_EX_VALUE;
    last_addr = a;
    last_n = n;
    memcpy(last_vals, v, n < sizeof last_vals ? n : sizeof last_vals);
    memcpy(&image[a], v, n);
    return MB_EX_NONE;
}

static const mb_slave_ops OPS = {0, img_read, img_write};

static uint16_t handle(const uint8_t *req, uint16_t len, uint8_t *resp)
{
    return mb_slave_handle(req, len, resp, MB_MAX_FRAME, &OPS);
}

static void test_modbus(void)
{
    uint8_t resp[MB_MAX_FRAME];

    /* CRC and request building against captured frames */
    uint8_t buf[32];
    CHECK(mb_build_read(buf, 0x0005, 2) == 8);
    const uint8_t r05[8] = {0x01, 0x03, 0x00, 0x05, 0x00, 0x02, 0xD4, 0x0A};
    CHECK(memcmp(buf, r05, 8) == 0);
    mb_build_read(buf, 0x0400, 12);
    const uint8_t r400[8] = {0x01, 0x03, 0x04, 0x00, 0x00, 0x0C, 0x44, 0xFF};
    CHECK(memcmp(buf, r400, 8) == 0);
    mb_build_read(buf, 0x040C, 12);
    const uint8_t r40c[8] = {0x01, 0x03, 0x04, 0x0C, 0x00, 0x0C, 0x84, 0xFC};
    CHECK(memcmp(buf, r40c, 8) == 0);
    const uint8_t clock_vals[3] = {0x40, 12, 1};
    CHECK(mb_build_write(buf, 0x0002, clock_vals, 3) == 15);
    const uint8_t wclock[15] = {0x01, 0x10, 0x00, 0x02, 0x00, 0x03, 0x06, 0x00, 0x40, 0x00, 0x0C, 0x00, 0x01, 0x47, 0x46};
    CHECK(memcmp(buf, wclock, 15) == 0);

    /* slave: direct read of the radio address (power-up of the radio module) */
    memset(image, 0, sizeof image);
    image[P300_REG_RADIO_HI] = 0x12;
    image[P300_REG_RADIO_LO] = 0x34;
    uint16_t n = handle(r05, 8, resp);
    uint8_t data[64];
    CHECK(n == 9 && mb_parse_read(resp, n, data, sizeof data) == 4);
    CHECK(data[0] == 0 && data[1] == 0x12 && data[2] == 0 && data[3] == 0x34);

    /* packed read Reg 0-23: two byte registers per Modbus register */
    for (uint8_t i = 0; i < P300_REGS; i++)
        image[i] = (uint8_t)(i + 1);
    n = handle(r400, 8, resp);
    CHECK(n == 29 && mb_parse_read(resp, n, data, sizeof data) == 24);
    CHECK(data[0] == 1 && data[1] == 2 && data[23] == 24);
    n = handle(r40c, 8, resp);
    CHECK(n == 29 && mb_parse_read(resp, n, data, sizeof data) == 24 && data[0] == 25 && data[23] == 48);

    /* write Reg 7 = 0x21 (summer mode on): the response is the captured one of the original */
    const uint8_t w7[11] = {0x01, 0x10, 0x00, 0x07, 0x00, 0x01, 0x02, 0x00, 0x21, 0x67, 0xFF};
    n = handle(w7, 11, resp);
    const uint8_t a7[8] = {0x01, 0x10, 0x00, 0x07, 0x00, 0x01, 0xB0, 0x08};
    CHECK(n == 8 && memcmp(resp, a7, 8) == 0);
    CHECK(last_addr == 7 && last_n == 1 && last_vals[0] == 0x21);
    CHECK(mb_parse_write(resp, n, 7, 1));

    /* clock: Reg 2-4 in one write; response as captured from the original (Teensy test) */
    n = handle(wclock, 15, resp);
    const uint8_t aclock[8] = {0x01, 0x10, 0x00, 0x02, 0x00, 0x03, 0x21, 0xC8};
    CHECK(n == 8 && memcmp(resp, aclock, 8) == 0);
    CHECK(last_addr == 2 && last_n == 3 && last_vals[0] == 0x40 && last_vals[1] == 12 && last_vals[2] == 1);

    /* timer program delete: Reg 512-517 = 0 in one write */
    const uint8_t wdel[21] = {0x01, 0x10, 0x02, 0x00, 0x00, 0x06, 0x0C, 0, 0, 0, 0, 0, 0,
                              0, 0, 0, 0, 0, 0, 0xAB, 0xB7};
    n = handle(wdel, 21, resp);
    CHECK(n == 8 && last_addr == 0x200 && last_n == 6);
    /* timer program save: days, start, end, level (captured) */
    const uint8_t wdays[11] = {0x01, 0x10, 0x02, 0x01, 0x00, 0x01, 0x02, 0x00, 0x20, 0x85, 0x99};
    const uint8_t wstart[13] = {0x01, 0x10, 0x02, 0x02, 0x00, 0x02, 0x04, 0x00, 0x0A, 0x00, 0x2C, 0x4A, 0xC9};
    const uint8_t wend[13] = {0x01, 0x10, 0x02, 0x04, 0x00, 0x02, 0x04, 0x00, 0x0A, 0x00, 0x2D, 0x0B, 0x23};
    const uint8_t wlevel[11] = {0x01, 0x10, 0x02, 0x00, 0x00, 0x01, 0x02, 0x00, 0x01, 0x44, 0x50};
    CHECK(handle(wdays, 11, resp) == 8 && image[0x201] == 0x20);
    CHECK(handle(wstart, 13, resp) == 8 && image[0x202] == 10 && image[0x203] == 44);
    CHECK(handle(wend, 13, resp) == 8 && image[0x204] == 10 && image[0x205] == 45);
    CHECK(handle(wlevel, 11, resp) == 8 && image[0x200] == 1);

    /* exceptions and silence */
    uint8_t w47[11];
    const uint8_t v4 = 4;
    mb_build_write(w47, P300_REG_SERVICE_TEST, &v4, 1);
    n = handle(w47, 11, resp);
    CHECK(n == 5 && resp[1] == 0x90 && resp[2] == MB_EX_VALUE); /* Reg 47 refused by the application */
    uint8_t bad[8];
    memcpy(bad, r400, 8);
    bad[7] ^= 1;
    CHECK(handle(bad, 8, resp) == 0); /* CRC error: no answer */
    bad[0] = 2;
    CHECK(handle(bad, 8, resp) == 0); /* other slave */
    uint8_t fn6[8] = {0x01, 0x06, 0x00, 0x00, 0x00, 0x01};
    uint16_t c6 = crc16_modbus(fn6, 6);
    fn6[6] = (uint8_t)c6;
    fn6[7] = (uint8_t)(c6 >> 8);
    n = handle(fn6, 8, resp);
    CHECK(n == 5 && resp[1] == 0x86 && resp[2] == MB_EX_FUNCTION);

    /* frame reception: bytes with gaps < 8 ms belong together, silence ends the frame */
    mb_rx rx;
    memset(&rx, 0, sizeof rx);
    uint32_t t = 1000;
    for (int i = 0; i < 8; i++, t += 2)
        mb_rx_byte(&rx, r400[i], t);
    CHECK(mb_rx_frame(&rx, t) == 0);        /* not yet silent long enough */
    CHECK(mb_rx_frame(&rx, t + 10) == 8);   /* complete */
    CHECK(memcmp(rx.buf, r400, 8) == 0);
    CHECK(mb_rx_frame(&rx, t + 20) == 0);   /* collected once */
    /* a byte stamped after the caller took its time (interrupt between): not a gap */
    mb_rx_byte(&rx, 0x01, t + 100);
    CHECK(mb_rx_frame(&rx, t + 99) == 0);
}

/* ---------------------------------------------------------------- remote control behaviour */
#define SAT 0x20
#define SUN 0x40
#define MIN(h, m) ((uint32_t)(h) * 60u + (m))

static void tick(p300_remote *r, uint8_t day, uint8_t h, uint8_t m, int16_t t1)
{
    p300_remote_minute(r, day, h, m, t1, MIN(h, m));
}

/* gas index (Sensirion): steady air reads about 100 (VOC) / 1 (NOx); a drop of the VOC raw signal (more VOC) raises
 * the index well above 100 */
static void test_gas_index(void)
{
    GasIndexAlgorithmParams v, n;
    GasIndexAlgorithm_init(&v, GasIndexAlgorithm_ALGORITHM_TYPE_VOC);
    GasIndexAlgorithm_init(&n, GasIndexAlgorithm_ALGORITHM_TYPE_NOX);
    int32_t vi = 0, ni = 0;
    for (int t = 0; t < 3 * 3600; t++) {
        GasIndexAlgorithm_process(&v, 30000 + (t % 7) * 3, &vi);
        GasIndexAlgorithm_process(&n, 16000 + (t % 5) * 2, &ni);
    }
    CHECK(vi >= 90 && vi <= 110);
    CHECK(ni >= 1 && ni <= 3);
    for (int t = 0; t < 120; t++)
        GasIndexAlgorithm_process(&v, 27000, &vi);
    CHECK(vi > 200);
}

static void test_remote(void)
{
    p300_remote r;
    memset(&r, 0, sizeof r);
    p300_remote_init(&r, 2, 0);
    CHECK(r.level == 2 && r.program == -1 && p300_remote_reg30(&r) == P300_REG30_CLOSED);

    /* capture: level 3 by hand at 10:42, program Sat 10:44-10:45 level 1 */
    const uint8_t prog[6] = {1, SAT, 10, 44, 10, 45};
    p300_remote_write_programs(&r, 0, prog, 6, MIN(10, 41));
    CHECK(p300_remote_set_level(&r, 3, MIN(10, 42)));
    tick(&r, SAT, 10, 43, 40);
    CHECK(r.level == 3 && r.program == -1);
    tick(&r, SAT, 10, 44, 40);
    CHECK(r.level == 1 && r.program == 0 && p300_remote_reg30(&r) == P300_REG30_PROGRAM);
    tick(&r, SAT, 10, 45, 40);
    CHECK(r.level == 3 && r.program == -1 && p300_remote_reg30(&r) == P300_REG30_CLOSED); /* back to level 3 */
    /* other day: nothing */
    tick(&r, SUN, 10, 44, 40);
    CHECK(r.level == 3 && r.program == -1);

    /* level set by hand while a program runs ends the program state */
    tick(&r, SAT, 10, 44, 40);
    CHECK(r.program == 0);
    p300_remote_set_level(&r, 2, MIN(10, 44));
    CHECK(r.program == -1 && r.level == 2);
    tick(&r, SAT, 10, 45, 40);
    CHECK(r.level == 2); /* end of a program that is no longer active changes nothing */

    /* deleting the running program restores the level */
    p300_remote_set_level(&r, 3, MIN(10, 43));
    tick(&r, SAT, 10, 44, 40);
    CHECK(r.program == 0 && r.level == 1);
    const uint8_t zero[6] = {0};
    p300_remote_write_programs(&r, 0, zero, 6, MIN(10, 44));
    CHECK(r.program == -1 && r.level == 3);

    /* overlapping programs keep the level saved first */
    const uint8_t pa[6] = {1, SAT, 8, 0, 9, 0}, pb[6] = {2, SAT, 8, 30, 9, 30};
    p300_remote_write_programs(&r, 0, pa, 6, MIN(7, 0));
    p300_remote_write_programs(&r, 6, pb, 6, MIN(7, 0));
    p300_remote_set_level(&r, 3, MIN(7, 59));
    tick(&r, SAT, 8, 0, 40);
    CHECK(r.level == 1 && r.program == 0);
    tick(&r, SAT, 8, 30, 40);
    CHECK(r.level == 2 && r.program == 1 && r.saved_level == 3);
    tick(&r, SAT, 9, 0, 40);
    CHECK(r.level == 2 && r.program == 1); /* program 0 ends, but program 1 is the active one */
    tick(&r, SAT, 9, 30, 40);
    CHECK(r.level == 3 && r.program == -1);

    /* start and end in the same minute: nothing (original skips both) */
    const uint8_t pc[6] = {1, SAT, 12, 0, 12, 0};
    p300_remote_write_programs(&r, 0, pc, 6, 0);
    p300_remote_write_programs(&r, 6, zero, 6, 0);
    tick(&r, SAT, 12, 0, 40);
    CHECK(r.level == 3 && r.program == -1);

    /* over midnight (the original skips it): Mo-Fr 20:00-06:10 level 1; Friday evening ends on Saturday */
    const uint8_t pn[6] = {1, 0x1F, 20, 0, 6, 10};
    p300_remote_write_programs(&r, 0, pn, 6, 0);
    tick(&r, 0x10, 20, 0, 40); /* Friday */
    CHECK(r.level == 1 && r.program == 0 && r.saved_level == 3);
    tick(&r, SAT, 6, 10, 40);
    CHECK(r.level == 3 && r.program == -1);
    tick(&r, SAT, 20, 0, 40); /* Saturday not set */
    CHECK(r.level == 3 && r.program == -1);
    tick(&r, SUN, 20, 0, 40);
    CHECK(r.program == -1);
    tick(&r, 0x01, 6, 10, 40); /* Monday morning: Sunday not set, nothing to end */
    CHECK(r.level == 3 && r.program == -1);
    tick(&r, 0x01, 20, 0, 40);
    tick(&r, 0x02, 6, 10, 40); /* Monday evening to Tuesday */
    CHECK(r.level == 3 && r.program == -1);

    /* one program ends in the minute the next starts (12.12.2026: the unit stayed at level 3 after 20:00) */
    const uint8_t ph[12] = {3, 0x7F, 19, 0, 20, 0, 1, SAT, 20, 0, 8, 30};
    p300_remote_set_level(&r, 2, 0);
    p300_remote_write_programs(&r, 0, ph, 12, 0);
    tick(&r, SAT, 19, 0, 40);
    CHECK(r.level == 3 && r.program == 0 && r.saved_level == 2);
    tick(&r, SAT, 20, 0, 40);
    CHECK(r.level == 1 && r.program == 1 && r.saved_level == 2);
    tick(&r, SUN, 8, 30, 40);
    CHECK(r.level == 2 && r.program == -1);
    const uint8_t pz[6] = {3, 0x7F, 9, 0, 9, 0}; /* same start and end: skipped */
    p300_remote_write_programs(&r, 0, pz, 6, 0);
    tick(&r, SUN, 9, 0, 40);
    CHECK(r.level == 2 && r.program == -1);

    /* level 3 by hand falls back to level 2 after 240 min, also without a valid time (day_bit 0) */
    p300_remote r3;
    memset(&r3, 0, sizeof r3);
    p300_remote_init(&r3, 2, 0);
    p300_remote_set_level(&r3, 3, 0);
    for (uint32_t k = 1; k <= 240; k++)
        p300_remote_minute(&r3, 0, 0, 0, 40, k);
    CHECK(r3.level == 3);
    p300_remote_minute(&r3, 0, 0, 0, 40, 241);
    CHECK(r3.level == 2 && r3.saved_level == 2);
    p300_remote_set_level(&r3, 3, 300); /* J8 or another source active: no count */
    r3.ext_source = true;
    for (uint32_t k = 301; k <= 700; k++)
        p300_remote_minute(&r3, 0, 0, 0, 40, k);
    CHECK(r3.level == 3);
    r3.ext_source = false;

    /* power-up inside a program: it runs, ends at its end minute and returns to the level at power-up */
    p300_remote rp;
    memset(&rp, 0, sizeof rp);
    p300_remote_init(&rp, 2, 0);
    p300_remote_write_programs(&rp, 0, pn, 6, 0);
    CHECK(!p300_remote_resume(&rp, 0x04, 12, 0, 0));           /* Wednesday noon: outside */
    CHECK(p300_remote_resume(&rp, 0x04, 23, 0, 0) && rp.level == 1 && rp.program == 0 && rp.saved_level == 2);
    tick(&rp, 0x08, 6, 10, 40);
    CHECK(rp.level == 2 && rp.program == -1);
    CHECK(p300_remote_resume(&rp, 0x08, 5, 0, 0) && rp.level == 1); /* Thursday morning, started Wednesday */
    p300_remote_set_level(&rp, 2, 0);
    CHECK(!p300_remote_resume(&rp, SUN, 5, 0, 0));             /* Saturday evening not set */
    CHECK(!p300_remote_resume(&rp, 0x04, 6, 10, 0));           /* end minute: over */
    CHECK(!p300_remote_resume(&rp, 0, 23, 0, 0));              /* no valid time */
}

static void test_level_modes(void)
{
    p300_remote r;
    memset(&r, 0, sizeof r);
    p300_remote_init(&r, 2, 0);

    /* level 1F: 36 min level 1, 24 min off, repeated */
    CHECK(p300_remote_set_level(&r, P300_LEVEL_1F, 1000));
    CHECK(p300_remote_fan_level(&r, 1000) == 1);
    CHECK(p300_remote_fan_level(&r, 1035) == 1);
    CHECK(p300_remote_fan_level(&r, 1036) == 0);
    CHECK(p300_remote_fan_level(&r, 1059) == 0);
    CHECK(p300_remote_fan_level(&r, 1060) == 1);
    CHECK(!p300_remote_set_level(&r, 5, 1000) && !p300_remote_set_level(&r, 8, 1000));

    /* standby: level 0 for Reg 42 hours, then level 2 */
    r.standby_h = 2;
    p300_remote_set_level(&r, 0, 2000);
    CHECK(p300_remote_fan_level(&r, 2000) == 0 && p300_remote_standby_left(&r, 2030) == 90);
    p300_remote_minute(&r, SAT, 0, 0, 40, 2119);
    CHECK(r.level == 0);
    p300_remote_minute(&r, SAT, 0, 0, 40, 2120);
    CHECK(r.level == 2 && p300_remote_standby_left(&r, 2120) == 0);

    /* summer mode only from T1 >= 15 degC, ends below 14 degC with level 2 */
    CHECK(!p300_remote_command(&r, P300_CMD_SUMMER_ON, 40));
    CHECK(!r.summer && r.command == P300_CMD_SUMMER_ON); /* stored, no effect (capture) */
    p300_remote_command(&r, P300_CMD_SUMMER_ON, 150);
    CHECK(r.summer);
    p300_remote_set_level(&r, 3, 3000);
    p300_remote_minute(&r, SAT, 0, 0, 141, 3001);
    CHECK(r.summer && r.level == 3);
    p300_remote_minute(&r, SAT, 0, 0, 139, 3002);
    CHECK(!r.summer && r.level == 2);
    p300_remote_command(&r, P300_CMD_SUMMER_ON, 200);
    p300_remote_command(&r, P300_CMD_SUMMER_OFF, 200);
    CHECK(!r.summer);

    /* other commands */
    CHECK(p300_remote_command(&r, P300_CMD_CALIBRATE, 40));
    p300_remote_command(&r, P300_CMD_SOS, 40);
    CHECK(r.sos);
    p300_remote_command(&r, P300_CMD_COUNTDOWN_STOP, 40);
    CHECK(r.countdown_stop);
    p300_remote_command(&r, 0x55, 40);
    CHECK(r.command == 0x55);
}

/* ---------------------------------------------------------------- import from an original mainboard */
static void test_import(void)
{
    uint8_t reg[P300_REGS];
    memset(reg, 0, sizeof reg);
    reg[P300_REG_BASE_FLOW] = 14;      /* 140 m3/h */
    reg[P300_REG_RADIO_HI] = 0x12;     /* placeholder radio address */
    reg[P300_REG_RADIO_LO] = 0x34;
    reg[P300_REG_VARIANT] = 0;
    reg[P300_REG_FIREPLACE] = 4;       /* factory value */
    reg[P300_REG_BYPASS_TMAX] = 25;
    reg[P300_REG_BYPASS_TMIN] = 15;
    reg[P300_REG_SERVICE] = 0x1F;      /* 8000 h left */
    reg[P300_REG_SERVICE + 1] = 0x40;
    reg[P300_REG_STANDBY_H] = 2;
    reg[P300_REG_REF1] = 128;
    reg[P300_REG_REF2] = 119;
    reg[P300_REG_HOURS] = 0xE8;        /* 59616 h */
    reg[P300_REG_HOURS + 1] = 0xE0;
    p300_import im;
    uint8_t bits = p300_import_regs(reg, &im);
    CHECK(bits == (MIGR_FOUND | MIGR_RADIO | MIGR_SETTINGS | MIGR_HOURS | MIGR_SERVICE | MIGR_REFERENCE));
    CHECK(im.n_cfg == 7);
    CHECK(im.cfg[0].id == CFG_RADIO_ADDR && im.cfg[0].value == 0x1234);
    CHECK(im.cfg[1].id == CFG_BASE_FLOW && im.cfg[1].value == 140);
    CHECK(im.cfg[2].id == CFG_VARIANT && im.cfg[2].value == 0);
    CHECK(im.cfg[3].id == CFG_BYPASS_TMAX && im.cfg[3].value == 250);
    CHECK(im.cfg[4].id == CFG_BYPASS_TMIN && im.cfg[4].value == 150);
    CHECK(im.cfg[5].id == CFG_FIREPLACE && im.cfg[5].value == 4);
    CHECK(im.cfg[6].id == CFG_STANDBY_H && im.cfg[6].value == 2);
    CHECK(im.hours == 59616 && im.service_left_h == 8000);
    CHECK(im.ref_exhaust == 1792 && im.ref_supply == 1666);
    /* AP450, no radio address, no references, service value out of range */
    reg[P300_REG_VARIANT] = 2;
    reg[P300_REG_RADIO_HI] = 0xFF;
    reg[P300_REG_REF1] = 0;
    reg[P300_REG_SERVICE] = 0xFF;
    bits = p300_import_regs(reg, &im);
    CHECK(!(bits & (MIGR_RADIO | MIGR_REFERENCE | MIGR_SERVICE)) && (bits & MIGR_SETTINGS));
    CHECK(im.cfg[0].id == CFG_BASE_FLOW && im.cfg[1].id == CFG_VARIANT && im.cfg[1].value == 1);

    /* programs: one valid (Sat 10:44-10:45 level 1, capture), one 1F, one unused (0xFF), one invalid */
    uint8_t prog[P300_PROG_BYTES];
    memset(prog, 0xFF, sizeof prog);
    uint8_t p0[6] = {1, 0x20, 10, 44, 10, 45}, p1[6] = {9, 0x1F, 22, 0, 6, 0}, p2[6] = {2, 0x01, 25, 0, 6, 0};
    memcpy(prog, p0, 6);
    memcpy(prog + 6, p1, 6);
    memcpy(prog + 12, p2, 6);
    CHECK(!p300_programs_empty(prog));
    CHECK(p300_import_programs(prog) == 2);
    CHECK(memcmp(prog, p0, 6) == 0 && memcmp(prog + 6, p1, 6) == 0);
    for (unsigned i = 12; i < sizeof prog; i++)
        CHECK(prog[i] == 0);
    memset(prog, 0, sizeof prog);
    CHECK(p300_programs_empty(prog));
    CHECK(p300_import_programs(prog) == 0);
}

/* ---------------------------------------------------------------- gateway remote control <-> original mainboard */
/* one bus transaction: what the gateway sends goes to the simulated original (image[] above) */
static uint16_t gw_step(p300_gw *g, uint32_t now, uint8_t *fb_out)
{
    uint8_t tx[MB_MAX_FRAME], rx[MB_MAX_FRAME];
    uint16_t n = gw_mainboard_tx(g, tx, now);
    if (!n)
        return 0;
    uint16_t r = handle(tx, n, rx);
    return r ? gw_mainboard_rx(g, rx, r, fb_out, MB_MAX_FRAME, now + 40) : 0;
}

static void test_gateway(void)
{
    CHECK(p300_user_level(9) == 1 && p300_user_level(0) == 0 && p300_user_level(3) == 4 && p300_user_level(7) == 0xFF);
    CHECK(p300_reg_level(1) == 9 && p300_reg_level(2) == 1 && p300_reg_level(4) == 3 && p300_reg_level(5) == 0xFF);

    memset(image, 0, sizeof image);
    for (unsigned i = 0; i < P300_REGS; i++)
        image[i] = (uint8_t)(i + 0x10);
    image[P300_PROG_BASE + 1] = 0x20; /* program 0 on Saturday */
    p300_gw g;
    gw_init(&g, 0);
    uint8_t req[8], resp[MB_MAX_FRAME], fb[MB_MAX_FRAME];
    mb_build_read(req, 0x0400, 12);
    CHECK(gw_fb_request(&g, req, 8, resp, sizeof resp, 0) == 0); /* no image yet: silence */
    uint32_t t = 0;
    for (int i = 0; i < 100 && !(g.regs_valid && g.prog_valid); i++, t += 100)
        gw_step(&g, t, fb);
    CHECK(g.regs_valid && g.prog_valid && gw_online(&g, t));
    CHECK(gw_read(&g, 5) == 0x15 && gw_read(&g, P300_PROG_BASE + 1) == 0x20);

    /* read of the remote control: answered from the image, same bytes as the original */
    uint16_t n = gw_fb_request(&g, req, 8, resp, sizeof resp, t);
    uint8_t direct[MB_MAX_FRAME];
    uint16_t m = handle(req, 8, direct);
    CHECK(n == 29 && n == m && memcmp(resp, direct, n) == 0);
    mb_build_read(req, 0x0005, 2); /* radio address at power-up of the radio module */
    CHECK(gw_fb_request(&g, req, 8, resp, sizeof resp, t) == 9 && resp[4] == 0x15 && resp[6] == 0x16);

    /* write of the remote control: forwarded, the echo of the original is relayed, then read back at once */
    uint8_t wr[16], three = 3;
    uint16_t wl = mb_build_write(wr, P300_REG_LEVEL, &three, 1);
    CHECK(gw_fb_request(&g, wr, wl, resp, sizeof resp, t) == 0);
    n = gw_step(&g, t + 10, fb);
    CHECK(n == 8 && mb_parse_write(fb, n, 0, 1) && image[0] == 3);
    uint8_t tx[MB_MAX_FRAME];
    CHECK(gw_mainboard_tx(&g, tx, t + 60) == 8 && tx[2] == 0x04 && tx[3] == 0x00); /* Reg 0-23 again */
    uint8_t rx[MB_MAX_FRAME];
    m = handle(tx, 8, rx);
    gw_mainboard_rx(&g, rx, m, fb, sizeof fb, t + 100);
    gw_step(&g, t + 120, fb); /* Reg 24-47 */
    CHECK(gw_read(&g, 0) == 3);
    t += 1000;

    /* read outside the image: forwarded */
    mb_build_read(req, 0x0030, 2);
    CHECK(gw_fb_request(&g, req, 8, resp, sizeof resp, t) == 0);
    CHECK(gw_step(&g, t + 10, fb) == 9 && g.fb_forwarded == 2);

    /* own writes: Reg 12 and 47 refused, Reg 14 written */
    uint8_t v = 1, tmax = 26;
    CHECK(!gw_write(&g, P300_REG_VARIANT, &v, 1));
    CHECK(!gw_write(&g, 46, (uint8_t[]){0, 0}, 2));
    CHECK(gw_write(&g, P300_REG_BYPASS_TMAX, &tmax, 1));
    gw_step(&g, t + 100, fb);
    CHECK(image[P300_REG_BYPASS_TMAX] == 26 && g.writes_done == 1);

    /* mainboard silent: timeout, after GW_STALE_MS the remote control gets no answer any more */
    t += 2000;
    uint32_t to = g.timeouts;
    CHECK(gw_mainboard_tx(&g, tx, t) > 0);
    CHECK(gw_mainboard_tx(&g, tx, t + 100) == 0);
    gw_mainboard_tx(&g, tx, t + GW_TIMEOUT_MS + 1);
    CHECK(g.timeouts == to + 1);
    mb_build_read(req, 0x0400, 12);
    CHECK(gw_fb_request(&g, req, 8, resp, sizeof resp, t + GW_STALE_MS) == 0 && !gw_online(&g, t + GW_STALE_MS));

    /* capture of the internal variables: blocks 2 (set values/pressures) and 8, only 12-register reads */
    for (unsigned i = P300_REGS; i < GW_SCAN_BYTES; i++)
        image[i] = (uint8_t)(i ^ 0x5A);
    p300_gw s;
    gw_init(&s, 0);
    gw_scan(&s, (1u << 0) | (1u << 1) | (1u << 2) | (1u << 8), 1000, 0);
    t = 0;
    for (int i = 0; i < 200 && s.scan_seq < 3; i++, t += 50) {
        uint8_t q[MB_MAX_FRAME];
        uint16_t qn = gw_mainboard_tx(&s, q, t);
        if (!qn)
            continue;
        CHECK(q[1] != 0x03 || (q[4] == 0 && q[5] <= 12)); /* never more than 12 registers */
        uint8_t a[MB_MAX_FRAME];
        uint16_t an = handle(q, qn, a);
        gw_mainboard_rx(&s, a, an, fb, sizeof fb, t + 40);
    }
    CHECK(s.scan_seq >= 3 && s.scan_lost == 0 && s.regs_valid);
    CHECK(s.scan_area[5] == image[5] && s.scan_area[0x30] == image[0x30] && s.scan_area[0x47] == image[0x47]);
    CHECK(s.scan_area[8 * 24] == image[8 * 24] && s.scan_area[8 * 24 + 23] == image[8 * 24 + 23]);
    CHECK(s.scan_area[3 * 24] == 0); /* block 3 not asked */
    CHECK(t >= 2000 && t <= 3500); /* one cycle per second */
    /* block 2 for the sensor view without a capture: every GW_EXTRA_POLL_MS, 12 registers */
    {
        p300_gw e;
        gw_init(&e, 0);
        CHECK(gw_read_extra(&e, 0x3C) == -1);
        uint32_t te = 0;
        for (int i = 0; i < 200 && !e.extra_valid; i++, te += 50) {
            uint8_t q[MB_MAX_FRAME], a2[MB_MAX_FRAME];
            uint16_t qn = gw_mainboard_tx(&e, q, te);
            if (!qn)
                continue;
            CHECK(q[1] != 0x03 || (q[4] == 0 && q[5] <= 12));
            uint16_t an = handle(q, qn, a2);
            gw_mainboard_rx(&e, a2, an, fb, sizeof fb, te + 40);
        }
        CHECK(e.extra_valid && gw_read_extra(&e, 0x3C) == image[0x3C] && gw_read_extra(&e, 0x47) == image[0x47]);
        CHECK(gw_read_extra(&e, 0x48) == -1 && gw_read(&e, 0x3C) == -1); /* not part of the image of the remote */
    }
    /* timeout during a cycle: the cycle is dropped, the next one starts at its time */
    uint32_t seq = s.scan_seq;
    t = s.next_scan_ms;
    for (int i = 0; i < 10; i++, t += 50) { /* answer the polls until a capture block is on the bus */
        uint16_t qn = gw_mainboard_tx(&s, tx, t);
        if (qn && (tx[2] << 8 | tx[3]) >= 0x0418)
            break;
        if (qn) {
            uint8_t a[MB_MAX_FRAME];
            gw_mainboard_rx(&s, a, handle(tx, qn, a), fb, sizeof fb, t + 40);
        }
    }
    CHECK(s.pending && s.scan_block == 2);
    gw_mainboard_tx(&s, tx, t + GW_TIMEOUT_MS + 1);
    CHECK(s.scan_lost == 1 && s.scan_block == GW_SCAN_IDLE && s.scan_seq == seq);
    gw_scan(&s, 0, 0, t);
    CHECK(s.scan_mask == 0);
}

/* ---------------------------------------------------------------- AVR image and UPDI programmer */
static size_t make_image(uint8_t *out, const uint32_t *addr, const uint32_t *len, const uint8_t *const *data, int n)
{
    uint32_t total = 0;
    for (int i = 0; i < n; i++)
        total += len[i];
    memcpy(out, "P3AVRIMG", 8);
    out[8] = 1, out[9] = 0, out[10] = (uint8_t)n, out[11] = 0;
    for (int k = 0; k < 4; k++)
        out[12 + k] = (uint8_t)(total >> (8 * k));
    size_t o = 20 + 8 * (size_t)n;
    uint16_t crc = 0xFFFF;
    for (int i = 0; i < n; i++) {
        for (int k = 0; k < 4; k++) {
            out[20 + 8 * i + k] = (uint8_t)(addr[i] >> (8 * k));
            out[24 + 8 * i + k] = (uint8_t)(len[i] >> (8 * k));
        }
        memcpy(out + o, data[i], len[i]);
        crc = crc16_ccitt(crc, data[i], len[i]);
        o += len[i];
    }
    out[16] = (uint8_t)crc, out[17] = (uint8_t)(crc >> 8), out[18] = out[19] = 0;
    return o;
}

static uint8_t seg_a[1003], seg_b[0x3BE], img_buf[20 + 16 + sizeof seg_a + sizeof seg_b];

static void test_avr_image(void)
{
    for (unsigned i = 0; i < sizeof seg_a; i++)
        seg_a[i] = (uint8_t)(i * 7 + 1);
    for (unsigned i = 0; i < sizeof seg_b; i++)
        seg_b[i] = (uint8_t)(i * 13 + 5);
    const uint32_t addr[] = {0, 0x18000}, len[] = {sizeof seg_a, sizeof seg_b};
    const uint8_t *data[] = {seg_a, seg_b};
    size_t n = make_image(img_buf, addr, len, data, 2);
    avr_image img;
    CHECK(avr_image_parse(img_buf, n, 0x20000, &img) && img.n == 2 && img.bytes == sizeof seg_a + sizeof seg_b);
    CHECK(img.seg[1].addr == 0x18000 && img.seg[1].data[0] == seg_b[0]);
    CHECK(!avr_image_parse(img_buf, n, 0x18100, &img)); /* does not fit */
    img_buf[n - 1] ^= 1;
    CHECK(!avr_image_parse(img_buf, n, 0x20000, &img)); /* CRC */
    img_buf[n - 1] ^= 1;
    CHECK(!avr_image_parse(img_buf, n - 1, 0x20000, &img));
}

/* simulated AVR128DA48 behind the UPDI pin (behaviour as described in pymcuprog / the AVR DA datasheet) */
static struct {
    uint8_t flash[0x20000];
    uint8_t cs[16];
    uint8_t nvm_cmd;
    bool key_nvm, progmode, reset_held, dead, wrong_sig;
    uint8_t q[600];
    size_t qh, qt;
    /* parser */
    int state, need;
    uint8_t op, arg[8];
    int nargs;
    uint32_t ptr;
    int rep;
    unsigned flash_writes_without_erase, writes_outside_progmode, fuse_writes;
    uint8_t fuse[16];
} sim;

static void sim_out(uint8_t b) { sim.q[sim.qt++ % sizeof sim.q] = b; }

static int sim_read(uint32_t a)
{
    if (a >= 0x800000 && a < 0x820000)
        return sim.flash[a - 0x800000];
    if (a == 0x1002)
        return 0; /* NVMCTRL.STATUS: ready, no error */
    if (a >= 0x1050 && a < 0x1060)
        return sim.fuse[a - 0x1050];
    if (a >= 0x1100 && a < 0x1103)
        return sim.wrong_sig ? 0x55 : (int[]){0x1E, 0x97, 0x08}[a - 0x1100];
    return 0;
}

static void sim_write(uint32_t a, uint8_t v)
{
    if (!sim.progmode) {
        sim.writes_outside_progmode++;
        return;
    }
    if (a == 0x1000) {
        sim.nvm_cmd = v;
        return;
    }
    if (a >= 0x1050 && a < 0x1060) {
        if (sim.nvm_cmd == 0x13)
            sim.fuse[a - 0x1050] = v, sim.fuse_writes++;
        else
            sim.writes_outside_progmode++; /* counted as a wrong write */
        return;
    }
    if (a >= 0x800000 && a < 0x820000) {
        uint32_t o = a - 0x800000;
        if (sim.nvm_cmd == 0x08) /* page erase */
            memset(&sim.flash[o & ~0x1FFu], 0xFF, 512);
        else if (sim.nvm_cmd == 0x02) { /* write: flash bits only go from 1 to 0 */
            if ((sim.flash[o] & v) != v)
                sim.flash_writes_without_erase++;
            sim.flash[o] &= v;
        }
    }
}

enum { P_SYNC, P_OPC, P_ARGS, P_STS_DATA, P_ST16 };

static void sim_byte(uint8_t b)
{
    switch (sim.state) {
    case P_SYNC:
        if (b == 0x55)
            sim.state = P_OPC;
        return;
    case P_OPC:
        sim.op = b;
        sim.nargs = 0;
        if ((b & 0xF0) == 0x80) { /* LDCS */
            sim_out(sim.cs[b & 0x0F]);
            sim.state = P_SYNC;
        } else if ((b & 0xF0) == 0xC0 || b == 0xA0) { /* STCS / REPEAT: one argument */
            sim.need = 1, sim.state = P_ARGS;
        } else if (b == 0x08 || b == 0x48 || b == 0x6A) { /* LDS / STS / ST ptr, 24-bit address */
            sim.need = 3, sim.state = P_ARGS;
        } else if (b == 0xE0) { /* KEY 64 bit */
            sim.need = 8, sim.state = P_ARGS;
        } else if (b == 0x24) { /* LD *ptr++ byte */
            for (int i = 0; i < sim.rep; i++)
                sim_out((uint8_t)sim_read(sim.ptr++));
            sim.rep = 1;
            sim.state = P_SYNC;
        } else if (b == 0x65) { /* ST *ptr++ word */
            sim.need = 2 * sim.rep, sim.state = P_ST16;
        } else {
            sim.state = P_SYNC;
        }
        return;
    case P_ARGS:
        sim.arg[sim.nargs++] = b;
        if (sim.nargs < sim.need)
            return;
        sim.state = P_SYNC;
        if ((sim.op & 0xF0) == 0xC0) {
            uint8_t reg = sim.op & 0x0F;
            if (reg == 0x08) { /* ASI_RESET_REQ */
                if (b == 0x59)
                    sim.reset_held = true;
                else if (sim.reset_held) {
                    sim.reset_held = false;
                    sim.progmode = sim.key_nvm;
                    sim.cs[0x0B] = sim.progmode ? 0x08 : 0x00;
                }
            } else {
                sim.cs[reg] = b;
            }
        } else if (sim.op == 0xA0) {
            sim.rep = b + 1;
        } else if (sim.op == 0xE0) {
            sim.key_nvm = !memcmp(sim.arg, " gorPMVN", 8);
            sim.cs[0x07] = sim.key_nvm ? 0x10 : 0;
        } else {
            uint32_t a = (uint32_t)sim.arg[0] | (uint32_t)sim.arg[1] << 8 | (uint32_t)sim.arg[2] << 16;
            if (sim.op == 0x08) {
                sim_out((uint8_t)sim_read(a));
            } else if (sim.op == 0x6A) {
                sim.ptr = a;
                sim_out(0x40);
            } else { /* STS: ACK, then the data byte */
                sim.ptr = a;
                sim_out(0x40);
                sim.state = P_STS_DATA;
            }
        }
        return;
    case P_STS_DATA:
        sim_write(sim.ptr, b);
        sim_out(0x40);
        sim.state = P_SYNC;
        return;
    case P_ST16:
        sim_write(sim.ptr++, b);
        if (--sim.need == 0) {
            sim.rep = 1;
            sim.state = P_SYNC;
        }
        if (!(sim.cs[0x02] & 0x08) && !(sim.need & 1))
            sim_out(0x40); /* ACK per word unless RSD */
        return;
    }
}

static bool sim_send(void *ctx, const uint8_t *b, size_t n)
{
    (void)ctx;
    if (sim.dead)
        return true; /* nothing connected: the echo arrives, nothing else */
    for (size_t i = 0; i < n; i++)
        sim_byte(b[i]);
    return true;
}

static bool sim_recv(void *ctx, uint8_t *b, size_t n, uint32_t t)
{
    (void)ctx, (void)t;
    for (size_t i = 0; i < n; i++) {
        if (sim.qh == sim.qt)
            return false;
        b[i] = sim.q[sim.qh++ % sizeof sim.q];
    }
    return true;
}

static void sim_break(void *ctx)
{
    (void)ctx;
    sim.state = P_SYNC;
    sim.qh = sim.qt = 0;
}

static void sim_reset(void)
{
    memset(&sim, 0, sizeof sim);
    memset(sim.flash, 0x00, sizeof sim.flash); /* old firmware: all programmed */
    sim.fuse[5] = 0xC8;                        /* SYSCFG0 (reset value), BOOTSIZE/CODESIZE 0 */
    sim.cs[0x00] = 0x30;                       /* STATUSA: UPDI revision */
    sim.rep = 1;
}

static void test_updi(void)
{
    const uint32_t addr[] = {0, 0x18000}, len[] = {sizeof seg_a, sizeof seg_b};
    const uint8_t *data[] = {seg_a, seg_b};
    size_t n = make_image(img_buf, addr, len, data, 2);
    avr_image img;
    CHECK(avr_image_parse(img_buf, n, 0x20000, &img));
    updi_port port = {0, sim_send, sim_recv, sim_break, 0};

    sim_reset();
    CHECK(updi_flash(&port, &UPDI_AVR128DA48, &img) == UPDI_OK);
    CHECK(!memcmp(sim.flash, seg_a, sizeof seg_a) && !memcmp(&sim.flash[0x18000], seg_b, sizeof seg_b));
    CHECK(sim.flash[sizeof seg_a] == 0xFF && sim.flash[0x18000 + sizeof seg_b] == 0xFF); /* rest of the pages erased */
    CHECK(sim.flash[0x400] == 0x00 && sim.flash[0x17FFF] == 0x00); /* pages outside the image untouched */
    CHECK(sim.flash_writes_without_erase == 0 && sim.writes_outside_progmode == 0);
    CHECK(!sim.progmode || sim.cs[0x03] & 0x04); /* UPDI disabled at the end */
    CHECK((sim.cs[0x02] & 0x08) == 0);           /* ACKs on again */
    CHECK(sim.fuse[7] == STORE_FUSE_CODESIZE && sim.fuse[8] == STORE_FUSE_BOOTSIZE && sim.fuse_writes == 1);
    CHECK(sim.fuse[0] == 0x00 && sim.fuse[5] == 0xC8); /* other fuses untouched */
    bool changed;
    CHECK(updi_set_fuses(&port, &UPDI_AVR128DA48, &changed) == UPDI_OK && !changed && sim.fuse_writes == 1);
    sim_reset();
    sim.fuse[7] = 0x12;
    CHECK(updi_set_fuses(&port, &UPDI_AVR128DA48, &changed) == UPDI_OK && changed);
    CHECK(sim.fuse[7] == STORE_FUSE_CODESIZE && sim.fuse[8] == STORE_FUSE_BOOTSIZE && sim.flash[0] == 0x00);

    sim_reset();
    sim.wrong_sig = true;
    CHECK(updi_flash(&port, &UPDI_AVR128DA48, &img) == UPDI_ERR_SIGNATURE);
    CHECK(sim.flash[0] == 0x00 && sim.flash[0x18000] == 0x00); /* nothing written */

    sim_reset();
    sim.dead = true;
    CHECK(updi_flash(&port, &UPDI_AVR128DA48, &img) == UPDI_ERR_LINK);

    sim_reset();
    CHECK(updi_probe(&port) == UPDI_OK && !sim.reset_held && !sim.progmode && (sim.cs[0x03] & 0x04));
    sim_reset();
    sim.dead = true;
    CHECK(updi_probe(&port) == UPDI_ERR_LINK);
    sim_reset();
    uint8_t sig[3];
    CHECK(updi_read_signature(&port, &UPDI_AVR128DA48, sig) == UPDI_OK && sig[0] == 0x1E && sig[2] == 0x08);
}

int main(void)
{
    test_basics();
    test_modbus();
    test_remote();
    test_gas_index();
    test_level_modes();
    test_import();
    test_gateway();
    test_avr_image();
    test_updi();
    test_co2();
    printf(failures ? "%d FAILURES\n" : "all library tests passed\n", failures);
    return failures ? 1 : 0;
}
