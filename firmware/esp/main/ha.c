#include "ha.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "device.h"
#include "json_util.h"
#include "p300_regs.h"
#include "protocol.h"

#define B(x) ((x) ? "true" : "false")

typedef struct {
    const char *component, *key, *name;
    const char *extra; /* further JSON members, without leading comma; "%s" = node (topic root), at most 3 times */
} entity;

#define VT(k) "\"value_template\":\"{{ value_json." k " }}\""
#define TEMP(k) VT(k) ",\"device_class\":\"temperature\",\"unit_of_measurement\":\"°C\",\"state_class\":\"measurement\""
#define FLOW(k) VT(k) ",\"device_class\":\"volume_flow_rate\",\"unit_of_measurement\":\"m³/h\",\"state_class\":\"measurement\""
#define RPM(k) VT(k) ",\"unit_of_measurement\":\"rpm\",\"state_class\":\"measurement\",\"icon\":\"mdi:fan\""

static const entity ENTITIES[] = {
    {"fan", "fan", "Ventilation",
     "\"state_value_template\":\"{{ 'OFF' if value_json.level == 0 else 'ON' }}\","
     "\"command_topic\":\"%s/set/fan\",\"percentage_command_topic\":\"%s/set/fan_speed\","
     "\"percentage_state_topic\":\"%s/state\",\"percentage_value_template\":\"{{ value_json.level }}\","
     "\"speed_range_min\":1,\"speed_range_max\":4"},
    {"select", "level", "Level",
     "\"value_template\":\"{{ ['Off','1F','1','2','3'][value_json.level] if value_json.level is number else None }}\","
     "\"command_topic\":\"%s/set/level\",\"options\":[\"Off\",\"1F\",\"1\",\"2\",\"3\"],\"icon\":\"mdi:fan-speed-1\""},
    {"sensor", "t1", "Outdoor air", TEMP("t1")},
    {"sensor", "t2", "Supply air", TEMP("t2")},
    {"sensor", "t3", "Extract air", TEMP("t3")},
    {"sensor", "t4", "Exhaust air", TEMP("t4")},
    {"sensor", "flow_exhaust", "Extract flow", FLOW("flow_exhaust")},
    {"sensor", "flow_supply", "Supply flow", FLOW("flow_supply")},
    {"sensor", "rpm_exhaust", "Extract fan", RPM("rpm_exhaust")},
    {"sensor", "rpm_supply", "Supply fan", RPM("rpm_supply")},
    {"sensor", "hr_supply", "Heat recovery supply",
     VT("hr_supply") ",\"unit_of_measurement\":\"%%\",\"state_class\":\"measurement\",\"icon\":\"mdi:heat-wave\""},
    {"sensor", "hr_extract", "Heat recovery extract",
     VT("hr_extract") ",\"unit_of_measurement\":\"%%\",\"state_class\":\"measurement\",\"icon\":\"mdi:heat-wave\""},
    {"sensor", "state", "State", VT("state_text") ",\"icon\":\"mdi:information-outline\""},
    {"sensor", "error_code", "Error code",
     VT("error_code") ",\"icon\":\"mdi:alert-circle-outline\",\"entity_category\":\"diagnostic\""},
    {"sensor", "calibration", "Calibration", VT("calibration") ",\"icon\":\"mdi:tune\",\"entity_category\":\"diagnostic\""},
    {"sensor", "hours", "Operating hours",
     VT("hours") ",\"device_class\":\"duration\",\"unit_of_measurement\":\"h\",\"state_class\":\"total_increasing\","
                 "\"entity_category\":\"diagnostic\""},
    {"sensor", "service_left_h", "Service in",
     VT("service_left_h") ",\"device_class\":\"duration\",\"unit_of_measurement\":\"h\",\"icon\":\"mdi:air-filter\""},
    {"binary_sensor", "bypass", "Bypass",
     "\"value_template\":\"{{ 'ON' if value_json.bypass_open else 'OFF' }}\",\"device_class\":\"opening\""},
    {"switch", "summer", "Summer mode",
     "\"value_template\":\"{{ 'ON' if value_json.summer else 'OFF' }}\",\"command_topic\":\"%s/set/summer\","
     "\"icon\":\"mdi:weather-sunny\""},
    {"number", "bypass_tmax", "Bypass T max",
     VT("bypass_tmax") ",\"command_topic\":\"%s/set/bypass_tmax\",\"min\":20,\"max\":30,\"step\":1,"
                       "\"unit_of_measurement\":\"°C\",\"entity_category\":\"config\""},
    {"number", "bypass_tmin", "Bypass T min",
     VT("bypass_tmin") ",\"command_topic\":\"%s/set/bypass_tmin\",\"min\":10,\"max\":20,\"step\":1,"
                       "\"unit_of_measurement\":\"°C\",\"entity_category\":\"config\""},
    {"button", "calibrate", "Start calibration",
     "\"command_topic\":\"%s/set/calibrate\",\"entity_category\":\"config\",\"icon\":\"mdi:tune\""},
    {"binary_sensor", "maintenance", "Maintenance due",
     "\"value_template\":\"{{ 'ON' if value_json.maintenance_due > 0 else 'OFF' }}\",\"device_class\":\"problem\","
     "\"icon\":\"mdi:wrench-clock\""},
    {"sensor", "maintenance_next", "Next maintenance", VT("maintenance_next") ",\"icon\":\"mdi:wrench-clock\""},
    {"sensor", "co2", "CO2 extract air",
     VT("co2") ",\"device_class\":\"carbon_dioxide\",\"unit_of_measurement\":\"ppm\",\"state_class\":\"measurement\""},
    {"sensor", "co2_raw", "CO2 raw",
     VT("co2_raw") ",\"device_class\":\"carbon_dioxide\",\"unit_of_measurement\":\"ppm\",\"state_class\":\"measurement\","
                   "\"entity_category\":\"diagnostic\""},
    {"sensor", "co2_offset", "CO2 offset",
     VT("co2_offset") ",\"unit_of_measurement\":\"ppm\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\","
                      "\"icon\":\"mdi:tune-variant\""},
    {"sensor", "co2_baseline", "CO2 baseline",
     VT("co2_baseline") ",\"device_class\":\"carbon_dioxide\",\"unit_of_measurement\":\"ppm\",\"state_class\":\"measurement\","
                        "\"entity_category\":\"diagnostic\""},
    {"sensor", "co2_source", "CO2 source",
     VT("co2_source") ",\"unit_of_measurement\":\"l/h\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\","
                      "\"icon\":\"mdi:account-group\""},
    {"button", "co2_calibrate", "CO2 calibration (outdoor air)",
     "\"command_topic\":\"%s/set/co2_calibrate\",\"entity_category\":\"config\",\"icon\":\"mdi:molecule-co2\""},
    {"update", "firmware", "Firmware",
     "\"state_topic\":\"%s/update\",\"command_topic\":\"%s/set/install_update\",\"payload_install\":\"install\","
     "\"device_class\":\"firmware\",\"entity_category\":\"config\""},
};

/* AVR mode only (sensor ports, demand mode, bypass settings of the AVR, Home Assistant control) */
#define AIR(k) "\"state_topic\":\"%s/air\",\"value_template\":\"{{ value_json." k " }}\""
#define AIRP(i, f) AIR("places[" #i "]." f)
#define RH(i, n) {"sensor", "rh" #i, n " humidity", AIRP(i - 1, "rh") ",\"device_class\":\"humidity\",\"unit_of_measurement\":\"%%\",\"state_class\":\"measurement\""}
#define PCO2(i, n) {"sensor", "co2_t" #i, n " CO2", AIRP(i - 1, "co2") ",\"device_class\":\"carbon_dioxide\",\"unit_of_measurement\":\"ppm\",\"state_class\":\"measurement\""}
#define PM(i, n) {"sensor", "pm25_t" #i, n " PM2.5", AIRP(i - 1, "pm25") ",\"device_class\":\"pm25\",\"unit_of_measurement\":\"µg/m³\",\"state_class\":\"measurement\""}
#define VOC(i, n) {"sensor", "voc_t" #i, n " VOC index", AIRP(i - 1, "voc") ",\"state_class\":\"measurement\",\"icon\":\"mdi:molecule\""}, \
                  {"sensor", "nox_t" #i, n " NOx index", AIRP(i - 1, "nox") ",\"state_class\":\"measurement\",\"icon\":\"mdi:molecule\""}, \
                  {"sensor", "voc_raw_t" #i, n " VOC raw", AIRP(i - 1, "voc_raw") ",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\",\"icon\":\"mdi:molecule\""}, \
                  {"sensor", "nox_raw_t" #i, n " NOx raw", AIRP(i - 1, "nox_raw") ",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\",\"icon\":\"mdi:molecule\""}
#define SHT(i, n) {"sensor", "sht_t" #i, n " SHT45", AIRP(i - 1, "sht") ",\"device_class\":\"temperature\",\"unit_of_measurement\":\"°C\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\""}, \
                  {"sensor", "ntc_t" #i, n " NTC", AIRP(i - 1, "ntc") ",\"device_class\":\"temperature\",\"unit_of_measurement\":\"°C\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\""}
#define PLACE(i, n) RH(i, n), PCO2(i, n), PM(i, n), VOC(i, n), SHT(i, n)
static const entity ENT_AVR[] = {
    PLACE(1, "T1 Outdoor"), PLACE(2, "T2 Supply"), PLACE(3, "T3 Extract"), PLACE(4, "T4 Exhaust"),
    {"sensor", "mcu_esp", "ESP32-C6 temperature", AIR("mcu.esp") ",\"device_class\":\"temperature\",\"unit_of_measurement\":\"°C\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\""},
    {"sensor", "mcu_avr", "AVR temperature", AIR("mcu.avr") ",\"device_class\":\"temperature\",\"unit_of_measurement\":\"°C\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\""},
    {"sensor", "esp_heap", "ESP32-C6 free memory", AIR("mcu.esp_heap") ",\"device_class\":\"data_size\",\"unit_of_measurement\":\"B\",\"state_class\":\"measurement\",\"entity_category\":\"diagnostic\""},
    {"switch", "demand", "Demand mode",
     "\"value_template\":\"{{ 'ON' if value_json.demand_mode else 'OFF' }}\",\"command_topic\":\"%s/set/demand\",\"icon\":\"mdi:auto-mode\""},
    {"number", "co2_target", "CO2 target",
     VT("co2_target") ",\"command_topic\":\"%s/set/co2_target\",\"min\":0,\"max\":2000,\"step\":10,\"mode\":\"box\","
                      "\"unit_of_measurement\":\"ppm\",\"icon\":\"mdi:molecule-co2\""},
    {"button", "co2_target_profile", "CO2 target from the profile",
     "\"command_topic\":\"%s/set/co2_target_profile\",\"icon\":\"mdi:restore\""},
    {"sensor", "demand_flow", "Demand flow", FLOW("demand_flow")},
    {"sensor", "demand_co2", "Demand CO2", VT("demand_co2") ",\"unit_of_measurement\":\"%%\",\"entity_category\":\"diagnostic\",\"icon\":\"mdi:gauge\""},
    {"sensor", "demand_rh", "Demand humidity", VT("demand_rh") ",\"unit_of_measurement\":\"%%\",\"entity_category\":\"diagnostic\",\"icon\":\"mdi:gauge\""},
    {"switch", "ha_control", "Home Assistant controls the flow",
     "\"value_template\":\"{{ 'ON' if value_json.ha_control else 'OFF' }}\",\"command_topic\":\"%s/set/ha_control\",\"icon\":\"mdi:home-assistant\""},
    {"number", "ha_flow", "Flow (Home Assistant control)",
     "\"value_template\":\"{{ value_json.ha_flow if value_json.ha_flow is number else value_json.flow_exhaust }}\","
     "\"command_topic\":\"%s/set/ha_flow\",\"min\":0,\"max\":400,\"step\":5,\"unit_of_measurement\":\"m³/h\",\"icon\":\"mdi:fan\""},
#if P300_KINDLE /* optional, not in the released builds (protocol.h) */
    {"switch", "kindling", "Kindling aid",
     "\"value_template\":\"{{ 'ON' if value_json.kindling else 'OFF' }}\",\"command_topic\":\"%s/set/kindling\",\"icon\":\"mdi:fireplace\""},
#endif
    {"select", "bypass_goal", "Bypass goal",
     "\"value_template\":\"{{ value_json.bypass_goal }}\",\"command_topic\":\"%s/set/bypass_goal\",\"options\":[\"cool\",\"warm\"],"
     "\"entity_category\":\"config\",\"icon\":\"mdi:thermometer-auto\""},
    {"switch", "bypass_dew", "Bypass dew point check",
     "\"value_template\":\"{{ 'ON' if value_json.bypass_dew else 'OFF' }}\",\"command_topic\":\"%s/set/bypass_dew\","
     "\"entity_category\":\"config\",\"icon\":\"mdi:water-thermometer\""},
};
/* entities of older firmware: an empty retained config removes them in Home Assistant */
static const char *const GONE[][2] = {{"sensor", "co2_room"}, {"binary_sensor", "night"}, {"switch", "co2_control"},
                                      {"switch", "night_mode"}, {"switch", "preventilation"}};
#define N_ENT ((int)(sizeof ENTITIES / sizeof ENTITIES[0]))
#define N_AVR ((int)(sizeof ENT_AVR / sizeof ENT_AVR[0]))
#define N_GONE ((int)(sizeof GONE / sizeof GONE[0]))

int ha_entity_count(void) { return N_ENT + N_AVR + N_GONE; }

bool ha_discovery(const ha_device *d, int i, char *topic, size_t tmax, char *payload, size_t pmax)
{
    if (i < 0 || i >= N_ENT + N_AVR + N_GONE)
        return false;
    int n;
    if (i >= N_ENT + N_AVR) { /* removed entity */
        const char *const *g = GONE[i - N_ENT - N_AVR];
        n = snprintf(topic, tmax, "%s/%s/%s/%s/config", d->prefix, g[0], d->node, g[1]);
        if (pmax)
            payload[0] = 0;
        return n > 0 && (size_t)n < tmax && pmax;
    }
    const entity *e = i < N_ENT ? &ENTITIES[i] : &ENT_AVR[i - N_ENT];
    n = snprintf(topic, tmax, "%s/%s/%s/%s/config", d->prefix, e->component, d->node, e->key);
    if (n < 0 || (size_t)n >= tmax)
        return false;
    if (i >= N_ENT && !d->avr) { /* gateway: not available, removed */
        if (pmax)
            payload[0] = 0;
        return pmax > 0;
    }
    char extra[700], name[80], dev[80];
    n = snprintf(extra, sizeof extra, e->extra, d->node, d->node, d->node);
    if (n < 0 || (size_t)n >= sizeof extra)
        return false;
    json_esc(name, sizeof name, e->name);
    json_esc(dev, sizeof dev, d->name);
    bool own_state = strstr(e->extra, "\"state_topic\"") != NULL; /* the update entity has its own topic */
    bool has_state = strcmp(e->component, "button") != 0;
    n = snprintf(payload, pmax,
                 "{\"name\":\"%s\",\"unique_id\":\"%s_%s\",\"object_id\":\"%s_%s\",%s%s%s"
                 "\"availability_topic\":\"%s/availability\",%s,"
                 "\"device\":{\"identifiers\":[\"%s\"],\"name\":\"%s\",\"manufacturer\":\"P300 project\","
                 "\"model\":\"%s\",\"sw_version\":\"%s\"}}",
                 name, d->node, e->key, d->node, e->key, has_state && !own_state ? "\"state_topic\":\"" : "",
                 has_state && !own_state ? d->node : "", has_state && !own_state ? "/state\"," : "", d->node, extra,
                 d->node, dev, d->model, d->fw);
    return n > 0 && (size_t)n < pmax;
}

const char *ha_cal_text(const device_status *s, char *b, size_t n)
{
    static const char *const STEP[] = {"", "closing bypass", "pre-run", "rest (zero point)", "approaching point",
                                       "regulating"};
    switch (s->cal_state) {
    case DEV_CAL_RUNNING:
        if (s->cal_step == 0 || s->cal_step > 5)
            return "running";
        snprintf(b, n, "running: %s, %s", s->cal_point ? "low point" : "high point", STEP[s->cal_step]);
        return b;
    case DEV_CAL_OK: return "ok";
    case DEV_CAL_FAILED: return "failed";
    default: return "none";
    }
}

const char *ha_state_text(uint8_t s)
{
    switch (s) {
    case P300_ST_TEST: return "test";
    case P300_ST_NORMAL: return "normal";
    case P300_ST_FROST: return "frost protection";
    case P300_ST_CAL_INITIAL: return "calibration";
    case P300_ST_CAL_WEEKLY: return "weekly calibration";
    case P300_ST_UNCALIBRATED: return "not calibrated";
    case P300_ST_LOCKED: return "fan fault";
    case P300_ST_FROST_OFF: return "frost: fans off";
    case P300_ST_SOS: return "SOS";
    case P300_ST_CAL_FAILED: return "calibration failed";
    case P300_ST_SUPPLY_COLD: return "supply air too cold";
    case P300_ST_OFF: return "off";
    case P300_ST_SUMMER: return "summer mode";
    default: return "unknown";
    }
}

static void temp(char *o, size_t max, int16_t t)
{
    if (t == DEV_T_UNKNOWN)
        snprintf(o, max, "null");
    else
        snprintf(o, max, "%s%d.%d", t < 0 && t > -10 ? "-" : "", t / 10, abs(t % 10));
}

static void num_or_null(char *o, size_t max, bool valid, long v)
{
    if (valid)
        snprintf(o, max, "%ld", v);
    else
        snprintf(o, max, "null");
}

size_t ha_state_json(const device_status *s, const ha_extra *x, char *buf, size_t max)
{
    char t[4][12], lv[8], next[80], co2[6][10];
    num_or_null(co2[0], sizeof co2[0], s->co2_valid, s->co2_ppm);
    num_or_null(co2[1], sizeof co2[1], s->co2_valid, s->co2_raw);
    num_or_null(co2[2], sizeof co2[2], s->co2_valid, s->co2_offset);
    num_or_null(co2[3], sizeof co2[3], s->co2_valid && s->co2_baseline, s->co2_baseline);
    const msg_demand *d = &s->demand;
    char dm[8][8];
    num_or_null(dm[0], sizeof dm[0], s->demand_on && d->co2 != 0xFF, d->co2);
    num_or_null(dm[1], sizeof dm[1], s->demand_on && d->rh != 0xFF, d->rh);
    num_or_null(dm[2], sizeof dm[2], s->demand_on && d->dry != 0xFF, d->dry);
    num_or_null(dm[3], sizeof dm[3], s->demand_on, d->level);
    num_or_null(dm[4], sizeof dm[4], s->demand_on, d->flow);
    num_or_null(dm[6], sizeof dm[6], s->demand_on && d->voc != 0xFF, d->voc);
    num_or_null(dm[7], sizeof dm[7], s->demand_on && d->nox != 0xFF, d->nox);
    num_or_null(dm[5], sizeof dm[5], s->have_demand && s->ext_flow != 0xFFFF, s->ext_flow);
    num_or_null(co2[4], sizeof co2[4], s->have_demand, s->co2_target);
    if (s->co2_valid && s->co2_source_dlh != 0xFFFF)
        snprintf(co2[5], sizeof co2[5], "%u.%u", s->co2_source_dlh / 10u, s->co2_source_dlh % 10u);
    else
        snprintf(co2[5], sizeof co2[5], "null");
    uint8_t on = s->ctrl_funcs & (uint8_t)~s->ctrl_disabled;
    for (int i = 0; i < 4; i++)
        temp(t[i], sizeof t[i], s->t_c10[i]);
    json_esc(next, sizeof next, x && x->maint_next ? x->maint_next : "");
    char hr[2][8] = {"null", "null"};
    int hs, he;
    if (device_heat_recovery(s, &hs, &he)) {
        snprintf(hr[0], sizeof hr[0], "%d", hs);
        snprintf(hr[1], sizeof hr[1], "%d", he);
    }
    if (s->level == 0xFF)
        snprintf(lv, sizeof lv, "null");
    else
        snprintf(lv, sizeof lv, "%u", s->level);
    char ct[64];
    int n = snprintf(buf, max,
                     "{\"online\":%s,\"level\":%s,\"program_running\":%s,\"t1\":%s,\"t2\":%s,\"t3\":%s,\"t4\":%s,"
                     "\"flow_exhaust\":%u,\"flow_supply\":%u,\"rpm_exhaust\":%u,\"rpm_supply\":%u,\"state\":%u,"
                     "\"state_text\":\"%s\",\"bypass_open\":%s,\"summer\":%s,\"sos\":%s,\"base_flow\":%u,"
                     "\"bypass_tmax\":%u,\"bypass_tmin\":%u,\"hours\":%lu,\"service_left_h\":%u,"
                     "\"maintenance_due\":%d,\"maintenance_next\":\"%s\",\"co2\":%s,\"co2_raw\":%s,"
                     "\"co2_offset\":%s,\"co2_baseline\":%s,\"co2_days\":%u,"
                     "\"co2_source\":%s,\"co2_frc\":%u,\"auto_flow\":%u,\"co2_baseline_on\":%s,"
                     "\"demand_mode\":%s,\"demand_on\":%s,\"demand_level\":%s,\"demand_flow\":%s,\"demand_flow_min\":%u,"
                     "\"demand_flow_max\":%u,\"demand_co2\":%s,\"demand_rh\":%s,\"demand_dry\":%s,\"demand_hold\":%s,\"demand_rh_effect\":\"%s\",\"demand_voc\":%s,\"demand_nox\":%s,\"demand_out_bad\":%s,\"demand_pa_limit\":%s,\"demand_smoke\":%s,"
                     "\"co2_target\":%s,\"co2_target_set\":%s,\"ha_control\":%s,\"ha_flow\":%s,\"bypass_goal\":\"%s\","
                     "\"bypass_dew\":%s,\"ctrl_active\":%u,\"ctrl_disabled\":%u,\"hr_supply\":%s,\"hr_extract\":%s,\"error_code\":%u,\"calibration\":\"%s\","
                     "\"cal_step\":%u,\"cal_point\":%u,\"kindling\":%s}",
                     s->online ? "true" : "false", lv, s->program >= 0 ? "true" : "false", t[0], t[1], t[2], t[3],
                     s->flow_exhaust, s->flow_supply, s->rpm_exhaust, s->rpm_supply, s->state,
                     ha_state_text(s->state), s->bypass_open ? "true" : "false", s->summer ? "true" : "false",
                     s->sos ? "true" : "false", s->base_flow, s->bypass_tmax, s->bypass_tmin,
                     (unsigned long)s->hours, s->service_left_h, x ? x->maint_due : 0, next, co2[0], co2[1], co2[2],
                     co2[3], s->co2_days, co2[5], s->co2_frc, s->auto_flow, B(on & CTRL_F_BASELINE),
                     B(s->demand_mode), B(s->demand_on), dm[3], dm[4], s->demand_on ? d->flow_min : 0,
                     s->demand_on ? d->flow_max : 0, dm[0], dm[1], dm[2], B(s->demand_on && (d->flags & DEMAND_F_CO2_HOLD)),
                     d->flags & DEMAND_F_RH_WET ? "wets" : d->flags & DEMAND_F_RH_NONE ? "none" : "dries", dm[6], dm[7],
                     B(s->demand_on && (d->flags & DEMAND_F_OUT_BAD)), B(d->flags & DEMAND_F_PA_LIMIT), B(s->demand_on && (d->flags & DEMAND_F_SMOKE)),
                     co2[4], B(s->ext_co2 != 0xFFFF), B(s->ext_flow != 0xFFFF), dm[5], s->bypass_goal ? "warm" : "cool",
                     B(s->bypass_dew), s->ctrl_active, s->ctrl_disabled, hr[0], hr[1], s->error_code, ha_cal_text(s, ct, sizeof ct), s->cal_step, s->cal_point, B(s->kindle));
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

static bool is(const char *p, size_t len, const char *word) { return strlen(word) == len && !memcmp(p, word, len); }

static bool to_int(const char *p, size_t len, int lo, int hi, int *out)
{
    char b[12];
    if (!len || len >= sizeof b)
        return false;
    memcpy(b, p, len);
    b[len] = 0;
    char *end;
    double v = strtod(b, &end); /* HA sends numbers as "25" or "25.0" */
    if (*end || v < lo || v > hi || v != (int)v)
        return false;
    *out = (int)v;
    return true;
}

bool ha_command(const char *key, const char *p, size_t len, ha_action *a)
{
    static const char *const LEVELS[] = {"Off", "1F", "1", "2", "3"};
    int v;
    memset(a, 0, sizeof *a);
    if (!strcmp(key, "fan")) {
        a->kind = HA_ACT_LEVEL;
        if (is(p, len, "OFF"))
            a->value = 0;
        else if (is(p, len, "ON"))
            a->value = 3; /* level 2: normal ventilation */
        else
            return false;
        return true;
    }
    if (!strcmp(key, "fan_speed")) { /* value in speed_range 1-4; 0 = off */
        if (!to_int(p, len, 0, 4, &v))
            return false;
        a->kind = HA_ACT_LEVEL;
        a->value = (uint8_t)v;
        return true;
    }
    if (!strcmp(key, "level")) {
        for (int i = 0; i < 5; i++)
            if (is(p, len, LEVELS[i])) {
                a->kind = HA_ACT_LEVEL;
                a->value = (uint8_t)i;
                return true;
            }
        return false;
    }
    if (!strcmp(key, "summer")) {
        a->kind = HA_ACT_REG;
        a->reg = P300_REG_COMMAND;
        if (is(p, len, "ON"))
            a->value = P300_CMD_SUMMER_ON;
        else if (is(p, len, "OFF"))
            a->value = P300_CMD_SUMMER_OFF;
        else
            return false;
        return true;
    }
    if (!strcmp(key, "bypass_tmax") || !strcmp(key, "bypass_tmin")) {
        bool max = !strcmp(key, "bypass_tmax");
        if (!to_int(p, len, max ? 20 : 10, max ? 30 : 20, &v))
            return false;
        a->kind = HA_ACT_REG;
        a->reg = max ? P300_REG_BYPASS_TMAX : P300_REG_BYPASS_TMIN;
        a->value = (uint8_t)v;
        return true;
    }
    if (!strcmp(key, "calibrate")) {
        a->kind = HA_ACT_REG;
        a->reg = P300_REG_COMMAND;
        a->value = P300_CMD_CALIBRATE;
        return true;
    }
    if (!strcmp(key, "demand") || !strcmp(key, "bypass_dew")) { /* stored switch of the AVR */
        a->kind = HA_ACT_UNIT;
        a->ukey = !strcmp(key, "demand") ? "demand" : "bypass_dew";
        if (is(p, len, "ON"))
            a->num = 1;
        else if (is(p, len, "OFF"))
            a->num = 0;
        else
            return false;
        return true;
    }
    if (!strcmp(key, "bypass_goal")) {
        a->kind = HA_ACT_UNIT;
        a->ukey = "bypass_goal";
        if (is(p, len, "cool"))
            a->num = 0;
        else if (is(p, len, "warm"))
            a->num = 1;
        else
            return false;
        return true;
    }
    if (!strcmp(key, "co2_target")) { /* runtime target, 0 = CO2 control off */
        if (!to_int(p, len, 0, 2000, &v) || (v > 1 && v < 400)) /* 1 = outdoor level */
            return false;
        a->kind = HA_ACT_CO2_TARGET;
        a->num = v;
        return true;
    }
    if (!strcmp(key, "co2_target_profile")) {
        a->kind = HA_ACT_CO2_TARGET;
        a->num = 0xFFFF;
        return true;
    }
    if (!strcmp(key, "ha_flow")) { /* sets the flow and takes over the control */
        if (!to_int(p, len, 0, 400, &v))
            return false;
        a->kind = HA_ACT_FLOW;
        a->num = v;
        return true;
    }
    if (P300_KINDLE && !strcmp(key, "kindling")) { /* ON: kindling aid for the minutes of the setting, OFF: stop */
        a->kind = HA_ACT_KINDLE;
        if (is(p, len, "ON"))
            a->value = 1;
        else if (is(p, len, "OFF"))
            a->value = 0;
        else
            return false;
        return true;
    }
    if (!strcmp(key, "ha_control")) { /* ON: hold the flow running now; OFF: back to the unit */
        a->kind = HA_ACT_FLOW;
        if (is(p, len, "ON"))
            a->num = -1;
        else if (is(p, len, "OFF"))
            a->num = 0xFFFF;
        else
            return false;
        return true;
    }
    if (!strcmp(key, "co2_calibrate")) { /* module in outdoor / supply air: forced recalibration in the AVR */
        a->kind = HA_ACT_CO2_FRC;
        return true;
    }
    if (!strcmp(key, "install_update")) {
        a->kind = HA_ACT_INSTALL_UPDATE;
        return is(p, len, "install");
    }
    return false;
}
