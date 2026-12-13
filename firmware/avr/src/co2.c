/*
 * CO2 in the AVR (decision 17.11.2026: the XIAO never talks to the sensors, also not in gateway mode):
 *
 *  - Control sensor: SCD41 on CFG_CO2_PORT, or the first port with an SCD41. Its readings feed the software baseline
 *    (lib/co2_baseline.h); the corrected value feeds the demand estimate (co2_demand: CO2 source of the home from
 *    the mass balance, reported as source_dlh) and goes to the XIAO in MSG_CO2 together with raw value, offset and
 *    baseline. The flow comes from the demand mode (demand.c).
 *  - Baseline history in the EEPROM (EE_CO2, 0x0190, magic + CRC), written at the end of every day (RTC local day,
 *    without RTC every 24 h of uptime) and after an FRC / sensor change. Another serial number on the control port
 *    restarts the history (CO2_EV_SENSOR_NEW).
 *  - Maintenance calibration (CMD_CO2_FRC, datasheet v1.5 section 3.7.1): fans at the chosen level (automatic
 *    functions paused; 1F or off recommended, a strong air stream disturbs the sensor), wait at least 3 min until
 *    the last 3 min of readings lie within CO2_FRC_SPREAD ppm, then forced recalibration to the reference; time limit
 *    CO2_FRC_TIMEOUT_S. Readings during the FRC do not go into the baseline.
 */
#include "co2.h"

#include <string.h>

#include "co2_baseline.h"
#include "control.h"
#include "crc.h"
#include "proto.h"
#include "sensors.h"
#include "settings.h"
#include "systick.h"

#define MAGIC_CO2 0x5035u
#define CO2_VALID_MS 30000u      /* demand ends if no reading for this long (normally every 5 s) */
#define CO2_FRC_MIN_S 180u       /* datasheet: at least 3 min in periodic mode at constant concentration */
#define CO2_FRC_SPREAD 20u       /* max - min of the last 3 min (repeatability +-10 ppm, datasheet table 1) */
#define CO2_FRC_TIMEOUT_S 1800u
#define FRC_HIST 36u             /* 3 min at 5 s */

typedef struct __attribute__((packed)) {
    uint16_t magic;
    co2_persist p;
    uint16_t crc;
} co2_block;
_Static_assert(sizeof(co2_block) <= EE_CO2_MAX, "CO2 block too large for its EEPROM area");

static co2_bl bl;
static co2_demand dem;
static uint8_t ctl_port = 0xFF;
static uint16_t raw_last, ppm_last;
static uint32_t last_ms;
static uint16_t cur_day;            /* local day of the running day, 0 = no RTC */
static uint32_t day_start_ms;
static bool day_known;
/* FRC */
static uint8_t frc_phase, frc_port;
static uint16_t frc_ref;
static uint32_t frc_start_ms;
static uint16_t frc_hist[FRC_HIST];
static uint8_t frc_n, frc_i;

static void save(void)
{
    co2_block b;
    b.magic = MAGIC_CO2;
    b.p = bl.p;
    b.crc = crc16_ccitt(0xFFFF, (const uint8_t *)&b, sizeof b - 2u);
    co2_ee_write(&b, sizeof b);
}

static uint16_t today(void) { return rtc_time_valid() ? (uint16_t)(rtc_now() / 86400UL) : 0u; }

static void send_event(uint8_t code, uint8_t port, int16_t value, uint16_t ref)
{
    msg_co2_event e;
    e.code = code;
    e.port = port;
    e.value = value;
    e.ref_ppm = ref;
    e.day = today();
    const uint8_t *sn = scd41_serial(port);
    if (sn)
        memcpy(e.serial, sn, 6);
    else
        memset(e.serial, 0, 6);
    proto_send(MSG_CO2_EVENT, &e, sizeof e);
}

void co2_init(void)
{
    co2_block b;
    co2_ee_read(&b, sizeof b);
    if (b.magic == MAGIC_CO2 && b.crc == crc16_ccitt(0xFFFF, (const uint8_t *)&b, sizeof b - 2u) &&
        b.p.count <= CO2_DAYS && b.p.head < CO2_DAYS) {
        bl.p = b.p;
        co2_bl_restart(&bl);
    } else {
        co2_bl_init(&bl);
    }
    co2_demand_init(&dem);
    day_start_ms = millis();
}

static uint8_t control_port(void)
{
    int32_t want = cfg(CFG_CO2_PORT);
    if (want >= 0)
        return scd41_ready((uint8_t)want) ? (uint8_t)want : 0xFF;
    for (uint8_t i = 0; i < NODE_PORTS; i++)
        if (scd41_ready(i))
            return i;
    return 0xFF;
}

bool co2_corrected(void) { return (control_funcs() & CTRL_F_BASELINE) && bl.p.count >= CO2_MIN_DAYS; }

/* air volume of the home for the source estimate: 0.5 air changes per hour at the base flow (CFG_VOLUME is gone,
 * 11.12.2026) */
static uint16_t volume(void) { return (uint16_t)(2 * cfg(CFG_BASE_FLOW)); }

static bool fresh(uint32_t now) { return last_ms && (uint32_t)(now - last_ms) <= CO2_VALID_MS; }

uint16_t co2_ppm(uint32_t now) { return fresh(now) ? ppm_last : 0; }

bool co2_frc_active(void) { return frc_phase != CO2_FRC_IDLE; }

static void send_co2(void)
{
    msg_co2 m;
    m.port = ctl_port;
    m.flags = (uint8_t)((co2_corrected() ? CO2_FLAG_CORRECTED : 0) | (scd41_asc_off(ctl_port) ? CO2_FLAG_ASC_OFF : 0) |
                        (frc_phase ? CO2_FLAG_FRC : 0) |
                        (bl.p.home_delta == CO2_HOME_PENDING ? CO2_FLAG_FRC_PENDING : 0));
    m.raw_ppm = raw_last;
    m.ppm = ppm_last;
    m.offset = bl.p.offset;
    m.baseline = co2_bl_baseline(&bl, &m.baseline_src);
    m.days = bl.p.count;
    m.source_dlh = dem.g < 0 ? 0xFFFFu : (uint16_t)(dem.g / 100.0f + 0.5f);
    m.frc_phase = frc_phase;
    uint32_t el = frc_phase ? (millis() - frc_start_ms) / 1000u : 0;
    m.frc_left_s = frc_phase == CO2_FRC_WAIT && el < CO2_FRC_TIMEOUT_S ? (uint16_t)(CO2_FRC_TIMEOUT_S - el) : 0;
    const uint8_t *sn = scd41_serial(ctl_port);
    if (sn)
        memcpy(m.serial, sn, 6);
    else
        memset(m.serial, 0, 6);
    proto_send(MSG_CO2, &m, sizeof m);
}

void co2_reading(uint8_t port, uint16_t raw, uint32_t now)
{
    if (frc_phase == CO2_FRC_WAIT && port == frc_port) {
        frc_hist[frc_i] = raw;
        frc_i = (uint8_t)((frc_i + 1u) % FRC_HIST);
        if (frc_n < FRC_HIST)
            frc_n++;
    }
    ctl_port = control_port();
    if (port != ctl_port)
        return;
    const uint8_t *sn = scd41_serial(port);
    if (sn && memcmp(sn, bl.p.serial, 6)) {
        static const uint8_t zero[6];
        bool fresh_sensor = !memcmp(bl.p.serial, zero, 6) && bl.p.count == 0;
        if (!fresh_sensor) {
            co2_bl_init(&bl);
            co2_demand_init(&dem);
        }
        memcpy(bl.p.serial, sn, 6);
        save();
        if (!fresh_sensor)
            send_event(CO2_EV_SENSOR_NEW, port, 0, 0);
    }
    co2_bl_sample(&bl, raw, now / 1000u, frc_phase ? 0 : control_vent_class());
    raw_last = raw;
    ppm_last = co2_corrected() ? co2_bl_apply(&bl, raw) : raw;
    last_ms = now;
    co2_demand_sample(&dem, ppm_last, control_flow_exhaust(), now / 1000u, (uint16_t)cfg(CFG_CO2_OUTDOOR), volume());
    send_co2();
}

static void end_day(uint16_t day)
{
    int16_t before = bl.p.offset;
    msg_co2_day d;
    d.day = day;
    d.min_ppm = bl.day_min;
    d.decay_ppm = co2_bl_today_decay(&bl);
    bool had = bl.day_means >= CO2_DAY_MIN_MEANS;
    if (co2_bl_end_day(&bl, day, (uint16_t)cfg(CFG_CO2_OUTDOOR)))
        save();
    d.stored = had;
    d.baseline = co2_bl_baseline(&bl, &d.baseline_src);
    d.offset = bl.p.offset;
    memcpy(d.serial, bl.p.serial, 6);
    if (d.min_ppm != CO2_NONE || had)
        proto_send(MSG_CO2_DAY, &d, sizeof d);
    if (bl.p.offset != before)
        send_event(CO2_EV_OFFSET, ctl_port, bl.p.offset, (uint16_t)cfg(CFG_CO2_OUTDOOR));
}

static void frc_end(uint8_t code, int16_t value)
{
    send_event(code, frc_port, value, frc_ref);
    frc_phase = CO2_FRC_IDLE;
}

void co2_frc_done(uint8_t port, uint16_t w)
{
    if (frc_phase != CO2_FRC_RUN || port != frc_port)
        return;
    if (w == 0xFFFFu) {
        frc_end(CO2_EV_FRC_FAILED, 0);
        return;
    }
    int16_t corr = (int16_t)((int32_t)w - 0x8000L); /* datasheet: correction = word - 0x8000 */
    if (port == control_port() || port == ctl_port) {
        co2_bl_frc(&bl, corr, (uint16_t)cfg(CFG_CO2_OUTDOOR));
        save();
    }
    frc_end(CO2_EV_FRC_OK, corr);
}

uint8_t co2_cmd_frc(uint8_t port, uint16_t ref)
{
    if (frc_phase)
        return RES_BUSY;
    if (port == 0xFF)
        port = control_port();
    if (port >= NODE_PORTS || !scd41_ready(port))
        return RES_NO_HARDWARE;
    if (!ref)
        ref = (uint16_t)cfg(CFG_CO2_OUTDOOR);
    if (ref < 300 || ref > 2000)
        return RES_BAD_VALUE;
    frc_port = port;
    frc_ref = ref;
    frc_start_ms = millis();
    frc_n = frc_i = 0;
    frc_phase = CO2_FRC_WAIT;
    return RES_OK;
}

uint8_t co2_cmd_abort(void)
{
    if (frc_phase == CO2_FRC_WAIT)
        frc_end(CO2_EV_FRC_ABORTED, 0);
    else if (frc_phase == CO2_FRC_RUN)
        return RES_BUSY; /* sensor is executing the command (< 1 s) */
    return RES_OK;
}

uint8_t co2_cmd_reset(void)
{
    uint8_t sn[6];
    memcpy(sn, bl.p.serial, 6);
    co2_bl_init(&bl);
    memcpy(bl.p.serial, sn, 6);
    co2_demand_init(&dem);
    save();
    send_event(CO2_EV_RESET, ctl_port, 0, 0);
    return RES_OK;
}

static void frc_task(uint32_t now)
{
    if (frc_phase != CO2_FRC_WAIT)
        return;
    /* now is taken at the start of the main loop, CMD_CO2_FRC (proto_poll, same loop) sets frc_start_ms with millis()
     * a few ms later: signed, otherwise the difference wrapped to ~49 days and the calibration ended at once as
     * "not stable" (10.12.2026, same cause as cal_start_ms in control.c) */
    int32_t d = (int32_t)(now - frc_start_ms);
    uint32_t el = d > 0 ? (uint32_t)d / 1000u : 0;
    if (!scd41_ready(frc_port)) { /* fans off is allowed (still air, 1F off phase) since 10.12.2026 */
        frc_end(CO2_EV_FRC_ABORTED, 0);
        return;
    }
    if (el >= CO2_FRC_TIMEOUT_S) {
        frc_end(CO2_EV_FRC_UNSTABLE, 0);
        return;
    }
    if (el < CO2_FRC_MIN_S || frc_n < FRC_HIST)
        return;
    uint16_t lo = 0xFFFF, hi = 0;
    for (uint8_t i = 0; i < FRC_HIST; i++) {
        if (frc_hist[i] < lo)
            lo = frc_hist[i];
        if (frc_hist[i] > hi)
            hi = frc_hist[i];
    }
    if (hi - lo <= CO2_FRC_SPREAD && scd41_frc(frc_port, frc_ref))
        frc_phase = CO2_FRC_RUN;
}

void co2_task(uint32_t now)
{
    frc_task(now);
    /* day boundary: local day from the RTC, otherwise every 24 h of uptime */
    uint16_t d = today();
    if (d) {
        if (!day_known || cur_day == 0) {
            cur_day = d;
            day_known = true;
        } else if (d != cur_day) {
            end_day(cur_day);
            cur_day = d;
        }
        day_start_ms = now;
    } else if ((uint32_t)(now - day_start_ms) >= 86400000UL) {
        day_start_ms = now;
        end_day(0);
    }
}
