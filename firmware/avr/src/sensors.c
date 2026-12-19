/*
 * I2C sensors read by the AVR itself.
 *
 *  - SDP810 (Sensirion SDP8xx datasheet): address 0x25, continuous differential pressure with averaging (0x3615),
 *    read 9 bytes (dp, temperature, scale factor; each word + CRC-8). dp[Pa] = raw / scale.
 *    Both on TWI1 behind the TCA9548A (both have the fixed address 0x25), via J20. Each shares the channel of a sensor
 *    port (the node sensors use other addresses): extract -> exhaust side (exhaust fan) with port 0 (J30, channel 7),
 *    outdoor -> supply side (supply fan) with port 2 (J32, channel 6). A cable fault only blocks that channel.
 *  - TCA9548A at 0x70 on TWI1: sensor port n (J30 + n) = channel TCA_CHANNEL[n] (hardware/mainboard.py, TCA_CHANNEL).
 *  - Per port (sensor node): SHT45 0x44, SCD41 0x62, SGP41 0x59, SPS30 0x69. Commands from the Sensirion
 *    datasheets (local copies in docs/quellen/datenblaetter/).
 *  - RTC DS3231MZ at 0x68 on TCA channel 2: BCD calendar registers, kept in local time.
 * Every access behind the TCA selects its channel first and releases it afterwards.
 *
 * Every transfer is short (<= 7 ms for the 60-byte SPS30 read at 100 kHz); waits between command and read are
 * scheduled, not blocking, except the 1 ms command execution time of the SCD41.
 */
#include "sensors.h"

#include "sensirion_gas_index_algorithm.h"

#include <string.h>
#include <util/delay.h>

#include "board.h"
#include "co2.h"
#include "crc.h"
#include "proto.h"
#include "settings.h"
#include "systick.h"
#include "twi.h"

/* ------------------------------------------------------------------------------------------------ helpers */

static void put_cmd(uint8_t *b, uint16_t cmd)
{
    b[0] = (uint8_t)(cmd >> 8);
    b[1] = (uint8_t)cmd;
}

static void put_word(uint8_t *b, uint16_t v) /* word + CRC */
{
    b[0] = (uint8_t)(v >> 8);
    b[1] = (uint8_t)v;
    b[2] = crc8_sensirion(b, 2);
}

/* checks n words (3 bytes each) and extracts them */
static bool get_words(const uint8_t *b, uint8_t n, uint16_t *out)
{
    for (uint8_t i = 0; i < n; i++, b += 3) {
        if (crc8_sensirion(b, 2) != b[2])
            return false;
        out[i] = (uint16_t)((uint16_t)b[0] << 8 | b[1]);
    }
    return true;
}

static uint8_t send_cmd(uint8_t bus, uint8_t addr, uint16_t cmd)
{
    uint8_t b[2];
    put_cmd(b, cmd);
    return twi_xfer(bus, addr, b, 2, 0, 0);
}

/* ------------------------------------------------------------------------------------------------ TCA9548A */

#define TCA_ADDR 0x70
static bool tca_ok;

/* Channels, must match hardware/mainboard.py (TCA_CHANNEL, SDP_PORT_EX/SU, TCA_CH_RTC) */
/* Port 0..4 (J30..J34) -> TCA9548A channel */
static const uint8_t TCA_CHANNEL[NODE_PORTS] = {7, 4, 6, 5, 3};
#define TCA_CH_SDP_EXHAUST 7 /* shared with port 0 (J30) */
#define TCA_CH_SDP_SUPPLY 6  /* shared with port 2 (J32) */
#define TCA_CH_RTC 2

static bool tca_write(uint8_t mask)
{
    if (twi_xfer(TWI_BUS1, TCA_ADDR, &mask, 1, 0, 0) == TWI_OK)
        return true;
    tca_reset_pulse();
    return twi_xfer(TWI_BUS1, TCA_ADDR, &mask, 1, 0, 0) == TWI_OK;
}

static bool tca_channel(uint8_t ch) { return tca_write((uint8_t)(1u << ch)); }
static bool tca_select(uint8_t port) { return tca_write(port < NODE_PORTS ? (uint8_t)(1u << TCA_CHANNEL[port]) : 0u); }
static void tca_release(void) { tca_write(0); }

/* ------------------------------------------------------------------------------------------------ SDP810 */

#define SDP_ADDR 0x25
typedef struct {
    bool present;
    bool started;
    uint8_t fails;
    uint32_t next_ms;
    int32_t sum_mpa;
    uint8_t n;
    int32_t avg_mpa;
    uint32_t avg_ms;
} sdp_state;
static sdp_state sdp[2];

static const uint8_t SDP_CH[2] = {TCA_CH_SDP_EXHAUST, TCA_CH_SDP_SUPPLY};

static void sdp_probe(uint8_t i)
{
    sdp_state *s = &sdp[i];
    s->started = false;
    s->present = false;
    if (tca_channel(SDP_CH[i])) {
        s->present = twi_xfer(TWI_BUS1, SDP_ADDR, 0, 0, 0, 0) == TWI_OK;
        if (s->present) {
            /* stop a measurement still running: the SDP810 keeps its 3.3 V over a restart of the AVR (firmware
             * update) and then refuses the start command (datasheet: only "stop" is accepted while measuring,
             * 500 us until idle); seen as "no reading" after the update on the unit 05.12.2026 */
            send_cmd(TWI_BUS1, SDP_ADDR, 0x3FF9);
            _delay_ms(1);
        }
        if (s->present && send_cmd(TWI_BUS1, SDP_ADDR, 0x3615) == TWI_OK) /* continuous, dp, average till read */
            s->started = true;
        tca_release();
    }
    s->fails = 0;
    s->avg_mpa = PROTO_INVALID_I32;
}

static void sdp_task(uint8_t i, uint32_t now)
{
    sdp_state *s = &sdp[i];
    if (!time_reached(now, s->next_ms))
        return;
    if (!s->started) {
        s->next_ms = now + 10000u; /* retry detection every 10 s */
        sdp_probe(i);
        if (s->started)
            s->next_ms = now + 50u; /* first result after 8 ms (datasheet), be generous */
        return;
    }
    s->next_ms = now + 100u;
    uint8_t b[9];
    uint16_t w[3];
    bool ok = tca_channel(SDP_CH[i]);
    ok = ok && twi_xfer(TWI_BUS1, SDP_ADDR, 0, 0, b, 9) == TWI_OK;
    tca_release();
    if (ok && get_words(b, 3, w) && w[2]) {
        int32_t mpa = ((int32_t)(int16_t)w[0] * 1000L) / (int32_t)w[2];
        s->sum_mpa += mpa;
        s->n++;
        s->fails = 0;
    } else if (++s->fails >= 10) {
        s->started = false; /* lost: probe again */
        s->present = false;
        s->avg_mpa = PROTO_INVALID_I32;
        s->next_ms = now + 1000u;
    }
    if ((uint32_t)(now - s->avg_ms) >= 1000u) {
        s->avg_mpa = s->n ? s->sum_mpa / s->n : PROTO_INVALID_I32;
        s->sum_mpa = 0;
        s->n = 0;
        s->avg_ms = now;
    }
}

bool sdp_present(uint8_t i) { return sdp[i].present; }
int32_t sdp_mpa(uint8_t i) { return sdp[i].avg_mpa; }

/* ------------------------------------------------------------------------------------------------ TCA9548A */


/* ------------------------------------------------------------------------------------------------ nodes */

#define SHT45_ADDR 0x44
#define SCD41_ADDR 0x62
#define SGP41_ADDR 0x59
#define SPS30_ADDR 0x69
#define KIND_BIT(k) (uint8_t)(1u << ((k) - 1u))
enum { SCD_IDLE = 0, SCD_PERIODIC = 1, SCD_FRC_STOPPED = 2, SCD_FRC_SENT = 3 }; /* scd41_task */

typedef struct {
    uint8_t kinds; /* present sensors, KIND_BIT */
    /* SHT45 */
    bool sht_pending;
    uint32_t sht_due, sht_next;
    int16_t t_c100;
    uint16_t rh_c100;
    bool tr_valid;
    uint32_t tr_ms; /* time of the last SHT45 reading */
    /* SCD41 */
    uint8_t scd_state; /* SCD_* */
    uint32_t scd_next;
    bool scd_frc_req;
    uint16_t scd_frc_ref;
    bool scd_serial_ok, scd_asc_off;
    uint8_t scd_serial[6];
    /* SGP41 */
    bool sgp_pending;
    uint8_t sgp_cond; /* conditioning seconds left */
    uint32_t sgp_due, sgp_next;
    uint16_t voc_index, nox_index; /* 0 = not yet */
    uint32_t gi_start;             /* time of GasIndexAlgorithm_init */
    uint32_t gi_ms;                /* time of the last index */
    /* SPS30 */
    uint32_t sps_next;
    uint8_t fails;
} node_state;

static node_state nodes[NODE_PORTS];
static GasIndexAlgorithmParams gi[NODE_PORTS][2]; /* VOC, NOx per port (~170 bytes each) */
static uint32_t rescan_ms;
/* VOC baselines (msg_gas_state): states from the XIAO wait for an SGP41 that starts within GAS_RESTORE_MS */
#define GAS_RESTORE_MS 300000ul     /* an SGP41 started less than 5 min ago takes a state */
#define GAS_STATE_MIN_MS 10800000ul /* Sensirion: states only after 3 h of operation */
static msg_gas_state gas_pending;
static uint32_t gas_pending_ms, gas_report_ms;

static void gas_apply(uint8_t port, uint32_t now)
{
    if (!(gas_pending.valid & (1u << port)) || (uint32_t)(now - gas_pending_ms) > GAS_RESTORE_MS)
        return;
    GasIndexAlgorithm_set_states(&gi[port][0], gas_pending.mean[port], gas_pending.std[port]);
    gas_pending.valid &= (uint8_t)~(1u << port);
}

uint8_t sgp41_restore(const msg_gas_state *s, uint32_t now)
{
    gas_pending = *s;
    gas_pending_ms = now;
    for (uint8_t p = 0; p < NODE_PORTS; p++) /* already running: only if it started a moment ago */
        if ((nodes[p].kinds & KIND_BIT(NODE_SGP41)) && (uint32_t)(now - nodes[p].gi_start) < GAS_RESTORE_MS)
            gas_apply(p, now);
    return RES_OK;
}

static void gas_report(uint32_t now)
{
    if ((uint32_t)(now - gas_report_ms) < 60000ul)
        return;
    gas_report_ms = now;
    msg_gas_state m;
    memset(&m, 0, sizeof m);
    for (uint8_t p = 0; p < NODE_PORTS; p++)
        if ((nodes[p].kinds & KIND_BIT(NODE_SGP41)) && (uint32_t)(now - nodes[p].gi_start) >= GAS_STATE_MIN_MS) {
            GasIndexAlgorithm_get_states(&gi[p][0], &m.mean[p], &m.std[p]);
            m.valid |= (uint8_t)(1u << p);
        }
    if (m.valid)
        proto_send(MSG_GAS_STATE, &m, sizeof m);
}

static bool probe(uint8_t addr) { return twi_xfer(TWI_BUS1, addr, 0, 0, 0, 0) == TWI_OK; }

static void send_node(uint8_t port, uint8_t kind, const void *data, uint8_t len)
{
    uint8_t buf[2 + sizeof(node_sps30)];
    buf[0] = port;
    buf[1] = kind;
    memcpy(&buf[2], data, len);
    proto_send(MSG_NODE, buf, (uint8_t)(2u + len));
}

static void sps30_start(void)
{
    uint8_t b[5];
    put_cmd(b, 0x0010);        /* start measurement */
    put_word(&b[2], 0x0300);   /* output format: big endian IEEE754 float */
    twi_xfer(TWI_BUS1, SPS30_ADDR, b, 5, 0, 0);
}

static uint8_t scan_port(uint8_t port, uint32_t now)
{
    node_state *n = &nodes[port];
    uint8_t kinds = 0;
    if (!tca_select(port))
        return 0;
    if (probe(SHT45_ADDR))
        kinds |= KIND_BIT(NODE_SHT45);
    if (probe(SCD41_ADDR))
        kinds |= KIND_BIT(NODE_SCD41);
    if (probe(SGP41_ADDR))
        kinds |= KIND_BIT(NODE_SGP41);
    if (probe(SPS30_ADDR))
        kinds |= KIND_BIT(NODE_SPS30);
    uint8_t added = kinds & (uint8_t)~n->kinds;
    if (added & KIND_BIT(NODE_SCD41)) {
        send_cmd(TWI_BUS1, SCD41_ADDR, 0x3F86); /* stop periodic measurement (it may still run after our reset) */
        n->scd_state = SCD_IDLE;
        n->scd_frc_req = false;
        n->scd_serial_ok = n->scd_asc_off = false;
        n->scd_next = now + 500u;               /* datasheet: 500 ms after stop */
    }
    if (added & KIND_BIT(NODE_SGP41)) {
        n->sgp_cond = 10;                       /* datasheet: 10 s conditioning after power-up */
        GasIndexAlgorithm_init(&gi[port][0], GasIndexAlgorithm_ALGORITHM_TYPE_VOC);
        GasIndexAlgorithm_init(&gi[port][1], GasIndexAlgorithm_ALGORITHM_TYPE_NOX);
        n->voc_index = n->nox_index = 0;
        n->sgp_next = now;
        n->gi_start = now;
        gas_apply(port, now);
    }
    if (added & KIND_BIT(NODE_SPS30)) {
        sps30_start();
        n->sps_next = now + 1000u;
    }
    if (added & KIND_BIT(NODE_SHT45))
        n->sht_next = now;
    tca_release();
    if (kinds != n->kinds) {
        n->kinds = kinds;
        msg_event e = {EV_NODE_CHANGED, port};
        proto_send(MSG_EVENT, &e, sizeof e);
    }
    n->fails = 0;
    return kinds;
}

void nodes_send_presence(void)
{
    msg_node_presence p;
    for (uint8_t i = 0; i < NODE_PORTS; i++)
        p.kinds[i] = nodes[i].kinds;
    proto_send(MSG_NODE_PRESENCE, &p, sizeof p);
}

void nodes_rescan(void)
{
    uint32_t now = millis();
    tca_ok = probe(TCA_ADDR);
    if (!tca_ok) {
        tca_reset_pulse();
        tca_ok = probe(TCA_ADDR);
    }
    for (uint8_t i = 0; i < NODE_PORTS; i++)
        if (tca_ok)
            scan_port(i, now);
        else
            nodes[i].kinds = 0;
    nodes_send_presence();
    rescan_ms = now;
}

static void node_fail(uint8_t port)
{
    if (++nodes[port].fails >= 5) /* repeated failures: probe the port again */
        scan_port(port, millis());
}

static void sht45_task(uint8_t port, node_state *n, uint32_t now)
{
    if (!n->sht_pending && time_reached(now, n->sht_next)) {
        uint8_t c = 0xFD; /* measure T & RH, high repeatability, max. 8.3 ms */
        if (twi_xfer(TWI_BUS1, SHT45_ADDR, &c, 1, 0, 0) == TWI_OK) {
            n->sht_pending = true;
            n->sht_due = now + 10u;
        } else {
            node_fail(port);
        }
        n->sht_next = now + 2000u;
    } else if (n->sht_pending && time_reached(now, n->sht_due)) {
        n->sht_pending = false;
        uint8_t b[6];
        uint16_t w[2];
        if (twi_xfer(TWI_BUS1, SHT45_ADDR, 0, 0, b, 6) == TWI_OK && get_words(b, 2, w)) {
            node_sht45 d;
            d.t = (int16_t)(-4500 + (int32_t)((17500UL * w[0]) / 65535UL));
            int32_t rh = -600 + (int32_t)((12500UL * w[1]) / 65535UL);
            d.rh = (uint16_t)(rh < 0 ? 0 : rh > 10000 ? 10000 : rh);
            n->t_c100 = d.t;
            n->rh_c100 = d.rh;
            n->tr_valid = true;
            n->tr_ms = now;
            send_node(port, NODE_SHT45, &d, sizeof d);
        } else {
            node_fail(port);
        }
    }
}

/*
 * SCD41 (datasheet v1.5): after the stop (500 ms) read the serial number (0x3682, 1 ms), switch the automatic
 * self-calibration off (0x2416 word 0, 1 ms; not persisted, so it is repeated at every start; the baseline is
 * corrected in software, co2.c), then start periodic measurement (0x21B1, every 5 s). Forced recalibration
 * (section 3.7.1): stop (500 ms), 0x362F with the reference (400 ms), read the correction, start again.
 */

static void scd41_init_sensor(node_state *n)
{
    uint8_t b[9];
    uint16_t w[3];
    if (send_cmd(TWI_BUS1, SCD41_ADDR, 0x3682) == TWI_OK) {
        _delay_ms(1);
        if (twi_xfer(TWI_BUS1, SCD41_ADDR, 0, 0, b, 9) == TWI_OK && get_words(b, 3, w)) {
            for (uint8_t i = 0; i < 3; i++) {
                n->scd_serial[2 * i] = (uint8_t)(w[i] >> 8);
                n->scd_serial[2 * i + 1] = (uint8_t)w[i];
            }
            n->scd_serial_ok = true;
        }
    }
    put_cmd(b, 0x2416);
    put_word(&b[2], 0);
    n->scd_asc_off = twi_xfer(TWI_BUS1, SCD41_ADDR, b, 5, 0, 0) == TWI_OK;
    _delay_ms(1);
}

static void scd41_task(uint8_t port, node_state *n, uint32_t now)
{
    if (!time_reached(now, n->scd_next))
        return;
    if (n->scd_state == SCD_IDLE) {
        scd41_init_sensor(n);
        send_cmd(TWI_BUS1, SCD41_ADDR, 0x21B1); /* start periodic measurement, 5 s interval */
        n->scd_state = SCD_PERIODIC;
        n->scd_next = now + 5000u;
        return;
    }
    if (n->scd_state == SCD_FRC_STOPPED) {
        uint8_t b[5];
        put_cmd(b, 0x362F);
        put_word(&b[2], n->scd_frc_ref);
        if (twi_xfer(TWI_BUS1, SCD41_ADDR, b, 5, 0, 0) == TWI_OK) {
            n->scd_state = SCD_FRC_SENT;
            n->scd_next = now + 450u; /* 400 ms */
        } else {
            co2_frc_done(port, 0xFFFFu);
            n->scd_state = SCD_IDLE;
            n->scd_next = now;
        }
        return;
    }
    if (n->scd_state == SCD_FRC_SENT) {
        uint8_t b[3];
        uint16_t w = 0xFFFFu;
        if (twi_xfer(TWI_BUS1, SCD41_ADDR, 0, 0, b, 3) != TWI_OK || !get_words(b, 1, &w))
            w = 0xFFFFu;
        co2_frc_done(port, w);
        n->scd_state = SCD_IDLE; /* serial, ASC off and periodic measurement again */
        n->scd_next = now;
        return;
    }
    if (n->scd_frc_req) {
        n->scd_frc_req = false;
        send_cmd(TWI_BUS1, SCD41_ADDR, 0x3F86); /* stop periodic measurement, 500 ms */
        n->scd_state = SCD_FRC_STOPPED;
        n->scd_next = now + 550u;
        return;
    }
    n->scd_next = now + 1000u;
    uint8_t b[9];
    uint16_t w[3];
    if (send_cmd(TWI_BUS1, SCD41_ADDR, 0xE4B8) != TWI_OK) { /* get data ready status */
        node_fail(port);
        return;
    }
    _delay_ms(1);
    if (twi_xfer(TWI_BUS1, SCD41_ADDR, 0, 0, b, 3) != TWI_OK || !get_words(b, 1, w))
        return;
    if (!(w[0] & 0x07FF)) /* lower 11 bits 0 = no new data */
        return;
    if (send_cmd(TWI_BUS1, SCD41_ADDR, 0xEC05) != TWI_OK) /* read measurement */
        return;
    _delay_ms(1);
    if (twi_xfer(TWI_BUS1, SCD41_ADDR, 0, 0, b, 9) != TWI_OK || !get_words(b, 3, w)) {
        node_fail(port);
        return;
    }
    node_scd41 d;
    d.co2 = w[0];
    d.t = (int16_t)(-4500 + (int32_t)((17500UL * w[1]) / 65535UL));
    d.rh = (uint16_t)((10000UL * w[2]) / 65535UL);
    send_node(port, NODE_SCD41, &d, sizeof d);
    co2_reading(port, d.co2, now);
}

bool scd41_ready(uint8_t port)
{
    return port < NODE_PORTS && (nodes[port].kinds & KIND_BIT(NODE_SCD41)) && nodes[port].scd_state == SCD_PERIODIC;
}

const uint8_t *scd41_serial(uint8_t port)
{
    return port < NODE_PORTS && nodes[port].scd_serial_ok ? nodes[port].scd_serial : 0;
}

bool scd41_asc_off(uint8_t port) { return port < NODE_PORTS && nodes[port].scd_asc_off; }

bool scd41_frc(uint8_t port, uint16_t ref_ppm)
{
    if (!scd41_ready(port))
        return false;
    nodes[port].scd_frc_ref = ref_ppm;
    nodes[port].scd_frc_req = true;
    return true;
}

uint8_t node_kinds(uint8_t port) { return port < NODE_PORTS ? nodes[port].kinds : 0; }

bool sht45_at_port(uint8_t port, int16_t *t_c100, uint16_t *rh_c100)
{
    if (port >= NODE_PORTS)
        return false;
    const node_state *n = &nodes[port];
    if (!(n->kinds & KIND_BIT(NODE_SHT45)) || !n->tr_valid || (uint32_t)(millis() - n->tr_ms) > 10000u)
        return false;
    if (t_c100)
        *t_c100 = n->t_c100;
    if (rh_c100)
        *rh_c100 = n->rh_c100;
    return true;
}

bool sgp41_at_place(uint8_t place, uint16_t *voc, uint16_t *nox)
{
    int32_t map = cfg(CFG_SENSOR_MAP);
    uint32_t now = millis();
    for (uint8_t p = 0; place && p < NODE_PORTS; p++) {
        const node_state *n = &nodes[p];
        if (SMAP_LOC(map, p) == place && (n->kinds & KIND_BIT(NODE_SGP41)) && n->voc_index && (uint32_t)(now - n->gi_ms) < 10000u) {
            *voc = n->voc_index;
            *nox = n->nox_index;
            return true;
        }
    }
    return false;
}

bool sht45_at_place(uint8_t place, int16_t *t_c100, uint16_t *rh_c100)
{
    int32_t map = cfg(CFG_SENSOR_MAP);
    for (uint8_t p = 0; place && p < NODE_PORTS; p++)
        if (SMAP_LOC(map, p) == place && sht45_at_port(p, t_c100, rh_c100))
            return true;
    return false;
}

static void sgp41_task(uint8_t port, node_state *n, uint32_t now)
{
    if (!n->sgp_pending && time_reached(now, n->sgp_next)) {
        n->sgp_next = now + 1000u; /* the VOC/NOx index algorithm (on the XIAO) expects 1 Hz */
        /* compensation from the SHT45 on the same node, else the datasheet defaults (50 %RH, 25 degC) */
        uint16_t rh_t = 0x8000, t_t = 0x6666;
        if (n->tr_valid) {
            rh_t = (uint16_t)(((uint32_t)n->rh_c100 * 65535UL) / 10000UL);
            t_t = (uint16_t)(((uint32_t)(n->t_c100 + 4500) * 65535UL) / 17500UL);
        }
        uint8_t b[8];
        put_cmd(b, n->sgp_cond ? 0x2612 : 0x2619); /* execute conditioning / measure raw signals */
        put_word(&b[2], rh_t);
        put_word(&b[5], t_t);
        if (twi_xfer(TWI_BUS1, SGP41_ADDR, b, 8, 0, 0) == TWI_OK) {
            n->sgp_pending = true;
            n->sgp_due = now + 50u; /* max. 50 ms */
        } else {
            node_fail(port);
        }
    } else if (n->sgp_pending && time_reached(now, n->sgp_due)) {
        n->sgp_pending = false;
        uint8_t b[6];
        uint16_t w[2] = {0, 0};
        uint8_t words = n->sgp_cond ? 1 : 2;
        if (twi_xfer(TWI_BUS1, SGP41_ADDR, 0, 0, b, (uint8_t)(3u * words)) == TWI_OK && get_words(b, words, w)) {
            /* gas index at 1 Hz (sampling interval of the algorithm); the NOx signal comes after the conditioning */
            int32_t vi = 0, ni = 0;
            GasIndexAlgorithm_process(&gi[port][0], w[0], &vi);
            if (!n->sgp_cond)
                GasIndexAlgorithm_process(&gi[port][1], w[1], &ni);
            n->voc_index = (uint16_t)vi;
            n->nox_index = (uint16_t)ni;
            n->gi_ms = now;
            node_sgp41 d = {w[0], words == 2 ? w[1] : 0, n->sgp_cond ? 1 : 0, n->voc_index, n->nox_index};
            if (n->sgp_cond)
                n->sgp_cond--;
            send_node(port, NODE_SGP41, &d, sizeof d);
        } else {
            node_fail(port);
        }
    }
}

static uint16_t f_scaled(const uint8_t *b, float scale) /* 2 words (6 bytes incl. CRC), big endian float */
{
    uint32_t u = (uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[3] << 8 | b[4];
    float f;
    memcpy(&f, &u, 4);
    f *= scale;
    if (!(f > 0.0f)) /* also NaN */
        return 0;
    return f > 65534.0f ? 65534u : (uint16_t)(f + 0.5f);
}

static void sps30_task(uint8_t port, node_state *n, uint32_t now)
{
    if (!time_reached(now, n->sps_next))
        return;
    n->sps_next = now + 1000u;
    uint8_t b[60];
    uint8_t ptr[2];
    put_cmd(ptr, 0x0202); /* read data-ready flag */
    if (twi_xfer(TWI_BUS1, SPS30_ADDR, ptr, 2, 0, 0) != TWI_OK || twi_xfer(TWI_BUS1, SPS30_ADDR, 0, 0, b, 3) != TWI_OK) {
        node_fail(port);
        return;
    }
    if (crc8_sensirion(b, 2) != b[2] || b[1] != 1)
        return;
    put_cmd(ptr, 0x0300); /* read measured values: 10 floats */
    if (twi_xfer(TWI_BUS1, SPS30_ADDR, ptr, 2, 0, 0) != TWI_OK || twi_xfer(TWI_BUS1, SPS30_ADDR, 0, 0, b, 60) != TWI_OK)
        return;
    for (uint8_t i = 0; i < 60; i += 3)
        if (crc8_sensirion(&b[i], 2) != b[i + 2])
            return;
    node_sps30 d;
    d.mc_pm1 = f_scaled(&b[0], 10.0f);
    d.mc_pm25 = f_scaled(&b[6], 10.0f);
    d.mc_pm4 = f_scaled(&b[12], 10.0f);
    d.mc_pm10 = f_scaled(&b[18], 10.0f);
    d.nc_pm05 = f_scaled(&b[24], 10.0f);
    d.nc_pm1 = f_scaled(&b[30], 10.0f);
    d.nc_pm25 = f_scaled(&b[36], 10.0f);
    d.nc_pm4 = f_scaled(&b[42], 10.0f);
    d.nc_pm10 = f_scaled(&b[48], 10.0f);
    d.typical_size = f_scaled(&b[54], 1000.0f);
    send_node(port, NODE_SPS30, &d, sizeof d);
}

uint8_t sps30_clean(uint8_t port)
{
    if (port >= NODE_PORTS)
        return RES_BAD_VALUE;
    if (!(nodes[port].kinds & KIND_BIT(NODE_SPS30)))
        return RES_NO_HARDWARE;
    if (!tca_select(port))
        return RES_NO_HARDWARE;
    uint8_t r = send_cmd(TWI_BUS1, SPS30_ADDR, 0x5607); /* start fan cleaning (10 s) */
    tca_release();
    return r == TWI_OK ? RES_OK : RES_NO_HARDWARE;
}

static uint8_t node_rr; /* round robin: one port per call keeps every pass short */

static void nodes_task(uint32_t now)
{
    if (!tca_ok) {
        if ((uint32_t)(now - rescan_ms) > 60000u)
            nodes_rescan();
        return;
    }
    uint8_t port = node_rr;
    node_rr = (uint8_t)((node_rr + 1u) % NODE_PORTS);
    node_state *n = &nodes[port];
    if (!n->kinds) {
        if ((uint32_t)(now - rescan_ms) > 60000u) { /* look for newly connected nodes once a minute */
            rescan_ms = now;
            for (uint8_t i = 0; i < NODE_PORTS; i++)
                if (!nodes[i].kinds)
                    scan_port(i, now);
        }
        return;
    }
    if (!tca_select(port))
        return;
    if (n->kinds & KIND_BIT(NODE_SHT45))
        sht45_task(port, n, now);
    if (n->kinds & KIND_BIT(NODE_SCD41))
        scd41_task(port, n, now);
    if (n->kinds & KIND_BIT(NODE_SGP41))
        sgp41_task(port, n, now);
    if (n->kinds & KIND_BIT(NODE_SPS30))
        sps30_task(port, n, now);
    tca_release();
}

/* ------------------------------------------------------------------------------------------------ RTC */
/*
 * Analog Devices (Maxim) DS3231MZ at 0x68 on TCA9548A channel 2 (TWI1). Register map as in the DS3231 family (to be checked against the
 * DS3231M datasheet before the first power-up, see docs/mainboard-konzept.md):
 *   00h-06h seconds, minutes, hours (bit 6 = 12 h mode), day of week, date, month (bit 7 = century), year, all BCD
 *   0Eh control: bit 7 EOSC (0 = oscillator runs on VBAT), bit 6 BBSQW, bit 2 INTCN
 *   0Fh status:  bit 7 OSF (oscillator was stopped -> time invalid), bit 3 EN32KHZ
 * The RTC keeps local time like the original mainboard; the firmware converts to seconds since 1970 (local).
 */
#define RTC_ADDR 0x68
#define RTC_REG_TIME 0x00
#define RTC_REG_CTRL 0x0E
#define RTC_REG_STATUS 0x0F
#define RTC_STATUS_OSF 0x80
#define RTC_STATUS_EN32K 0x08

static bool rtc_ok, rtc_valid;
static uint32_t rtc_base_time, rtc_base_ms, rtc_next_read;

static bool rtc_read(uint8_t reg, uint8_t *d, uint8_t n)
{
    bool ok = tca_channel(TCA_CH_RTC) && twi_xfer(TWI_BUS1, RTC_ADDR, &reg, 1, d, n) == TWI_OK;
    tca_release();
    return ok;
}

static bool rtc_write(uint8_t reg, const uint8_t *d, uint8_t n)
{
    uint8_t b[8];
    b[0] = reg;
    memcpy(&b[1], d, n);
    bool ok = tca_channel(TCA_CH_RTC) && twi_xfer(TWI_BUS1, RTC_ADDR, b, (uint8_t)(n + 1u), 0, 0) == TWI_OK;
    tca_release();
    return ok;
}

static uint8_t bcd2bin(uint8_t v) { return (uint8_t)((v >> 4) * 10u + (v & 0x0Fu)); }
static uint8_t bin2bcd(uint8_t v) { return (uint8_t)(((v / 10u) << 4) | (v % 10u)); }

/* days since 1970-01-01 for a civil date (Howard Hinnant's algorithm), valid for 2000-2099 here */
static uint32_t days_from_civil(uint16_t y, uint8_t m, uint8_t d)
{
    y -= m <= 2;
    uint16_t era = y / 400u;
    uint16_t yoe = (uint16_t)(y - era * 400u);
    uint16_t doy = (uint16_t)((153u * (m + (m > 2 ? -3 : 9)) + 2u) / 5u + d - 1u);
    uint32_t doe = (uint32_t)yoe * 365u + yoe / 4u - yoe / 100u + doy;
    return (uint32_t)era * 146097u + doe - 719468u;
}

static void civil_from_days(uint32_t z, uint16_t *y, uint8_t *m, uint8_t *d)
{
    z += 719468u;
    uint32_t era = z / 146097u;
    uint32_t doe = z - era * 146097u;
    uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    uint32_t mp = (5u * doy + 2u) / 153u;
    *d = (uint8_t)(doy - (153u * mp + 2u) / 5u + 1u);
    *m = (uint8_t)(mp < 10 ? mp + 3 : mp - 9);
    *y = (uint16_t)(yoe + era * 400u + (*m <= 2));
}

static bool rtc_read_time(uint32_t *t)
{
    uint8_t b[7];
    if (!rtc_read(RTC_REG_TIME, b, 7))
        return false;
    uint8_t sec = bcd2bin(b[0] & 0x7F), min = bcd2bin(b[1] & 0x7F);
    uint8_t hour = (b[2] & 0x40) ? (uint8_t)(bcd2bin(b[2] & 0x1F) % 12u + ((b[2] & 0x20) ? 12u : 0u))
                                 : bcd2bin(b[2] & 0x3F);
    uint8_t date = bcd2bin(b[4] & 0x3F), month = bcd2bin(b[5] & 0x1F);
    uint16_t year = (uint16_t)(2000u + bcd2bin(b[6]) + ((b[5] & 0x80) ? 100u : 0u));
    if (month < 1 || month > 12 || date < 1 || date > 31 || hour > 23 || min > 59 || sec > 59)
        return false;
    *t = days_from_civil(year, month, date) * 86400UL + hour * 3600UL + min * 60UL + sec;
    return true;
}

bool rtc_present(void) { return rtc_ok; }
bool rtc_time_valid(void) { return rtc_ok && rtc_valid; }

uint32_t rtc_now(void)
{
    if (!rtc_time_valid())
        return 0;
    return rtc_base_time + (millis() - rtc_base_ms) / 1000u;
}

uint8_t rtc_set(uint32_t local_time)
{
    if (!rtc_ok)
        return RES_NO_HARDWARE;
    uint32_t days = local_time / 86400UL, rem = local_time % 86400UL;
    uint16_t y;
    uint8_t m, d;
    civil_from_days(days, &y, &m, &d);
    if (y < 2000 || y > 2199)
        return RES_BAD_VALUE;
    uint8_t b[7] = {bin2bcd((uint8_t)(rem % 60u)), bin2bcd((uint8_t)((rem / 60u) % 60u)), bin2bcd((uint8_t)(rem / 3600u)),
                    (uint8_t)((days + 4u) % 7u + 1u), /* 1 = Sunday (only used by alarms) */
                    bin2bcd(d), (uint8_t)(bin2bcd(m) | (y >= 2100 ? 0x80 : 0)), bin2bcd((uint8_t)(y % 100u))};
    if (!rtc_write(RTC_REG_TIME, b, 7))
        return RES_NO_HARDWARE;
    uint8_t st;
    if (rtc_read(RTC_REG_STATUS, &st, 1)) {
        st &= (uint8_t)~(RTC_STATUS_OSF | RTC_STATUS_EN32K); /* time valid again, 32 kHz output off */
        rtc_write(RTC_REG_STATUS, &st, 1);
    }
    rtc_valid = true;
    rtc_base_time = local_time;
    rtc_base_ms = millis();
    return RES_OK;
}

static void rtc_refresh(uint32_t now)
{
    uint8_t st;
    uint32_t t;
    if (rtc_read(RTC_REG_STATUS, &st, 1) && rtc_read_time(&t)) {
        rtc_valid = !(st & RTC_STATUS_OSF);
        rtc_base_time = t;
        rtc_base_ms = now;
    } else {
        rtc_valid = false;
    }
}

static void rtc_init(void)
{
    rtc_ok = tca_channel(TCA_CH_RTC) && probe(RTC_ADDR);
    tca_release();
    rtc_valid = false;
    if (!rtc_ok)
        return;
    /* oscillator also on VBAT (EOSC = 0), no square wave on battery, INTCN = 1 (INT/SQW not used, stays high) */
    uint8_t ctrl;
    if (rtc_read(RTC_REG_CTRL, &ctrl, 1)) {
        uint8_t want = (uint8_t)((ctrl & (uint8_t)~0xC0u) | 0x04u);
        if (want != ctrl)
            rtc_write(RTC_REG_CTRL, &want, 1);
    }
    uint8_t st;
    if (rtc_read(RTC_REG_STATUS, &st, 1) && (st & RTC_STATUS_EN32K)) { /* 32KHZ pin not connected: switch off */
        st &= (uint8_t)~RTC_STATUS_EN32K;
        st |= (uint8_t)(st & RTC_STATUS_OSF); /* keep OSF as it is */
        rtc_write(RTC_REG_STATUS, &st, 1);
    }
    rtc_refresh(millis());
}

static void rtc_task(uint32_t now)
{
    if (!rtc_ok || !time_reached(now, rtc_next_read))
        return;
    rtc_next_read = now + 60000u; /* re-sync the millis() extrapolation once a minute */
    rtc_refresh(now);
}

/* ------------------------------------------------------------------------------------------------ main */

void sensors_init(void)
{
    twi_init(TWI_BUS1); /* TWI0 is not connected (hardware 14.11.2026) */
    tca_reset_pulse();
    uint32_t now = millis();
    sdp_probe(0);
    sdp_probe(1);
    sdp[0].next_ms = sdp[1].next_ms = now + 50u;
    rtc_init();
    nodes_rescan();
}

void sensors_task(uint32_t now)
{
    sdp_task(0, now);
    sdp_task(1, now);
    nodes_task(now);
    gas_report(now);
    rtc_task(now);
}

uint8_t sensors_hw_flags(void)
{
    uint8_t f = 0;
    if (sdp[0].present)
        f |= HW_SDP_EXHAUST;
    if (sdp[1].present)
        f |= HW_SDP_SUPPLY;
    if (tca_ok)
        f |= HW_TCA;
    if (rtc_ok)
        f |= HW_RTC;
    return f;
}
