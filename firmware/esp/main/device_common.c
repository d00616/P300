#include <string.h>

#include "device.h"
#include "device_ops.h"
#include <stdarg.h>
#include "p300_level.h"
#include "p300_regs.h"
#include "protocol.h"
#include <stdio.h>

static int16_t temp(uint8_t raw) { return raw == 0x80 ? DEV_T_UNKNOWN : (int16_t)((int8_t)raw * 10); }

void device_status_from_regs(const uint8_t *r, device_status *s)
{
    memset(s, 0, sizeof *s);
    s->program = -1;
    s->level = 0xFF;
    for (int i = 0; i < 4; i++)
        s->t_c10[i] = s->t_ntc_c10[i] = DEV_T_UNKNOWN;
    s->mcu_avr_c10 = DEV_T_UNKNOWN;
    if (!r)
        return;
    s->level = p300_user_level(r[P300_REG_LEVEL]);
    for (int i = 0; i < 4; i++)
        s->t_c10[i] = s->t_ntc_c10[i] = temp(r[P300_REG_T1 + i]);
    s->flow_exhaust = (uint16_t)(r[P300_REG_FLOW_EXHAUST] * 2u);
    s->flow_supply = (uint16_t)(r[P300_REG_FLOW_SUPPLY] * 2u);
    s->rpm_exhaust = (uint16_t)(r[P300_REG_RPM1] << 8 | r[P300_REG_RPM1 + 1]);
    s->rpm_supply = (uint16_t)(r[P300_REG_RPM2] << 8 | r[P300_REG_RPM2 + 1]);
    s->state = r[P300_REG_STATE];
    s->bypass_open = (r[P300_REG_BYPASS_PROG] & P300_REG30_NOT_CLOSED) != 0;
    s->summer = r[P300_REG_STATE] == P300_ST_SUMMER;
    s->sos = r[P300_REG_STATE] == P300_ST_SOS;
    if ((r[P300_REG_BYPASS_PROG] & 0x7F) == P300_REG30_PROGRAM)
        s->program = 0; /* a program runs; which one is not in the registers */
    s->base_flow = (uint16_t)(r[P300_REG_BASE_FLOW] * 10u);
    s->bypass_tmax = r[P300_REG_BYPASS_TMAX];
    s->bypass_tmin = r[P300_REG_BYPASS_TMIN];
    s->hours = (uint32_t)(r[P300_REG_HOURS] << 8 | r[P300_REG_HOURS + 1]);
    s->service_left_h = (uint16_t)(r[P300_REG_SERVICE] << 8 | r[P300_REG_SERVICE + 1]);
    /* Error number and calibration from Reg 26 (gateway; the AVR mode refines both from its fault bits). Known values:
     * 0x08 Error 01, 0x0C Error 02/07 (failed initial calibration, shown as 02), 0x14 Error 08 (modbus-register.md) */
    switch (s->state) {
    case P300_ST_UNCALIBRATED: s->error_code = 1; s->cal_state = DEV_CAL_NONE; break;
    case P300_ST_CAL_FAILED: s->error_code = 2; s->cal_state = DEV_CAL_FAILED; break;
    case P300_ST_CAL_INITIAL:
    case P300_ST_CAL_WEEKLY: s->cal_state = DEV_CAL_RUNNING; break;
    case P300_ST_SUPPLY_COLD: s->error_code = 8; s->cal_state = DEV_CAL_OK; break;
    default: s->cal_state = DEV_CAL_OK; break;
    }
}

void sens_add_heat_recovery(sens_buf *sb)
{
    device_status s;
    int a, b;
    if (!device_get_status(&s) || !device_heat_recovery(&s, &a, &b)) {
        sens_add(sb, "Wärmerückgewinnung", "info", "braucht laufende Ventilatoren und Abluft mindestens 8 K wärmer als die Außenluft",
                 "–");
        return;
    }
    const char *st = "ok", *info = "Zuluft- / Abluftseite";
    if (s.bypass_open)
        info = "Bypass offen: niedrige Werte sind normal";
    else if (a < 60 && b < 60) {
        st = "fault";
        info = "beide niedrig: Bypass nicht zu oder Wärmetauscher verdreht (Gleichstrom)?";
    } else if (a - b > 15 || b - a > 15) {
        st = "fault";
        info = "Seiten unterschiedlich: Luft strömt zwischen den Luftströmen über (Dichtungen, Sitz des Wärmetauschers)?";
    } else if (a < 60 || b < 60) {
        st = "fault";
        info = "niedrig";
    }
    sens_add(sb, "Wärmerückgewinnung", st, info, "%d %% / %d %%", a, b);
}

size_t device_fault_text(uint32_t mask, char *buf, size_t max)
{
    static const char *const NAMES[FAULT_COUNT] = {
        [FAULT_UNCALIBRATED] = "nicht kalibriert",
        [FAULT_PRESSURE_UNREACHABLE] = "Kalibrierung: Druck nicht erreichbar (Filter, Ansaugung, Ventile?)",
        [FAULT_TEMP_SENSOR] = "Temperaturfühler offen oder kurzgeschlossen",
        [FAULT_PRESSURE_SENSOR] = "Drucksensor verloren",
        [FAULT_FAN] = "Ventilator dreht nicht, Ventilatoren gestoppt",
        [FAULT_FILTER] = "Filter",
        [FAULT_ICING] = "Kalibrierung: Vereisung des Wärmetauschers vermutet",
        [FAULT_SUPPLY_COLD] = "Zuluft zu kalt, Ventilatoren eine Zeit lang gestoppt",
        [FAULT_LINK] = "XIAO-Verbindung",
        [FAULT_I2C] = "I²C-Bus hängt",
        [FAULT_CONFIG] = "Einstellungen ungültig, Standardwerte geladen",
        [FAULT_RTC] = "Uhr hat ihre Zeit verloren",
        [FAULT_BYPASS_OVERRIDE] = "Bypass-Sicherung übergangen",
        [FAULT_BYPASS_IMPLAUSIBLE] = "Bypassstellung unplausibel (Wärmerückgewinnung)",
    };
    size_t o = 0;
    if (max)
        buf[0] = 0;
    for (int i = 1; i < FAULT_COUNT; i++)
        if (mask & FAULT_BIT(i)) {
            int n = snprintf(buf + o, max - o, "%s%s (%d)", o ? ", " : "", NAMES[i] ? NAMES[i] : "Störung", i);
            if (n < 0 || (size_t)n >= max - o)
                break;
            o += (size_t)n;
        }
    return o;
}

/* ---------------------------------------------------------------- sensor view */
static void sens_put(sens_buf *s, const char *fmt, ...)
{
    if (s->overflow)
        return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(s->b + s->o, s->max - s->o, fmt, ap);
    va_end(ap);
    if (n < 0 || (size_t)n >= s->max - s->o)
        s->overflow = true;
    else
        s->o += (size_t)n;
}

void sens_begin(sens_buf *s, char *buf, size_t max)
{
    s->b = buf;
    s->max = max;
    s->o = 0;
    s->first = true;
    s->overflow = max == 0;
    sens_put(s, "\"items\":[");
}

/* name, state and info are fixed texts of the firmware (no escaping needed) */
void sens_add(sens_buf *s, const char *name, const char *state, const char *info, const char *value_fmt, ...)
{
    char v[48];
    va_list ap;
    va_start(ap, value_fmt);
    vsnprintf(v, sizeof v, value_fmt, ap);
    va_end(ap);
    sens_put(s, "%s{\"name\":\"%s\",\"state\":\"%s\",\"value\":\"%s\",\"info\":\"%s\"}", s->first ? "" : ",", name,
             state, v, info ? info : "");
    s->first = false;
}

size_t sens_end(sens_buf *s)
{
    sens_put(s, "]");
    return s->overflow ? 0 : s->o;
}
