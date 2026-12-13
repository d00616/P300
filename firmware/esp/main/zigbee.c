#include "crumb.h"
#include "zigbee.h"

#include <stdio.h>
#include <string.h>

#include "sdkconfig.h"
#include "settings.h"

#ifndef CONFIG_P300_ZIGBEE

void zigbee_start(void) {}
bool zigbee_leave(void) { return false; }
bool zigbee_announce(void) { return false; }
bool zigbee_debug(bool on) { (void)on; return false; }
bool zigbee_link(int *lqi, int *rssi) { (void)lqi, (void)rssi; return false; }
size_t zigbee_json(char *buf, size_t max)
{
    int n = snprintf(buf, max, "{\"built\":false,\"enabled\":false,\"joined\":false,\"channel\":0,\"implemented\":0,"
                               "\"debug\":false,\"log\":[]}");
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

#else

#include "device.h"
#include "esp_coexist.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_zigbee_core.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "cJSON.h"
#include "ha.h"
#include "mqtt.h"
#include "settings.h"
#include "p300_regs.h"
#include "protocol.h"

static const char *TAG = "zigbee";

enum { EP_FAN = 1, EP_1F = 2, EP_T1 = 3, EP_SUMMER = 7, EP_CAL = 8, EP_FLOW = 9, EP_RPM = 11, EP_HR = 13, EP_ERR = 15, EP_CALSTATE = 16,
       EP_BP_GOAL = 17, EP_BP_TMAX = 18, EP_BP_TMIN = 19, /* 20-24 were the sensor ports until 10.12.2026 */
       EP_BP_DEW = 25, EP_DEMAND = 26, EP_CO2T = 27, EP_HACTRL = 28, EP_HAFLOW = 29,
       EP_VOC = 30, EP_NOX = 34 /* 30-33 / 34-37: VOC / NOx index at T1-T4 */,
       EP_KINDLE = 38 /* switch: kindling aid (ZB_ITEM_FIREPLACE) */ };
/* published only in AVR mode */
/* kindling aid only in builds with P300_KINDLE (protocol.h); otherwise the item is ignored */
#define ZB_ITEM_KINDLE (P300_KINDLE ? ZB_ITEM_FIREPLACE : 0u)
#define ZB_ITEM_AVR_ONLY (ZB_ITEM_AIR | ZB_ITEM_CO2 | ZB_ITEM_PM | ZB_ITEM_BYPASS | ZB_ITEM_DEMAND | ZB_ITEM_HACTRL | ZB_ITEM_GAS | \
                          ZB_ITEM_FIREPLACE)
#define KB(kind) (1u << ((kind) - 1)) /* kind bit as in msg_node_presence */
static uint8_t place_pub[4];   /* sensor kinds published on the endpoints T1-T4 (KB), fixed at start */
static int8_t place_port[4];    /* port of the sensor board at each place (sensor_map), -1 none */
static bool zb_owns_flow;       /* the flow was set over Zigbee: ends when the network is lost */

static bool running, joined;
/* parent link for the overview (11.12.2026): LQI of the frames received from it (an end device hears only its parent;
 * the neighbour table gave LQI 0 / RSSI 127 = unknown), averaged; no RSSI in the APS indication */
static volatile int16_t link_lqi = -1;
static int64_t link_us;
static bool aps_ind(esp_zb_apsde_data_ind_t ind)
{
    if (ind.lqi > 0) {
        link_lqi = link_lqi < 0 ? (int16_t)ind.lqi : (int16_t)((link_lqi * 3 + ind.lqi + 2) / 4);
        link_us = esp_timer_get_time();
    }
    return false; /* the stack processes the frame as usual */
}
bool zigbee_link(int *lqi, int *rssi)
{
    int16_t l = link_lqi;
    if (!joined || l < 0 || esp_timer_get_time() - link_us > 600 * 1000000LL) /* nothing heard for 10 min */
        return false;
    *lqi = l;
    *rssi = 0;
    return true;
}
static uint32_t items;
static uint8_t prev_level = 3; /* user level before 1F was switched on (default: level 2) */
static QueueHandle_t cmds;
/* debug mode: commands are only listed, not executed. A lease, renewed by the open dialog of the web UI every 2 s:
 * it ends DEBUG_LEASE_S after the last renewal, so a closed browser cannot leave Zigbee control switched off */
#define DEBUG_LEASE_S 15
static volatile int64_t debug_until_us;
static bool debug_on(void) { return esp_timer_get_time() < debug_until_us; }

typedef struct {
    uint8_t ep;
    uint8_t value;  /* on/off, fan mode, level */
    uint16_t cluster;
    float f;        /* Analog Output present value */
} zb_cmd;

/* last commands received, for the web UI (naming the entities in the coordinator) */
#define LOG_N 12
typedef struct {
    uint32_t t; /* seconds since start */
    uint8_t ep, value;
    bool done;
} zb_log;
static zb_log log_[LOG_N];
static uint8_t log_next, log_count;
static portMUX_TYPE log_mux = portMUX_INITIALIZER_UNLOCKED;

/* last signals of the stack (type, esp_err_t), for /api/zigbee: on 05.12.2026 the module joined again at 21:54, was
 * out of the network later and never searched again, without a trace of why */
#define SIG_N 16
typedef struct {
    uint32_t t; /* seconds since start */
    uint8_t type;
    int16_t st;
} zb_sig;
static zb_sig sig_[SIG_N];
static uint8_t sig_next, sig_count;
static uint32_t n_steer, n_join, n_leave, n_watchdog, n_rejoin;
static volatile bool stack_up; /* the stack runs (first signal): the scheduler may be used */
static volatile int64_t last_steer_us; /* last start of network steering, for the watchdog in state_task */

static void log_sig(uint8_t type, esp_err_t st)
{
    portENTER_CRITICAL(&log_mux);
    sig_[sig_next] = (zb_sig){(uint32_t)(esp_timer_get_time() / 1000000), type, (int16_t)st};
    sig_next = (uint8_t)((sig_next + 1) % SIG_N);
    if (sig_count < SIG_N)
        sig_count++;
    portEXIT_CRITICAL(&log_mux);
}

static void log_cmd(const zb_cmd *c, bool done)
{
    portENTER_CRITICAL(&log_mux);
    log_[log_next] = (zb_log){(uint32_t)(esp_timer_get_time() / 1000000), c->ep, c->value, done};
    log_next = (uint8_t)((log_next + 1) % LOG_N);
    if (log_count < LOG_N)
        log_count++;
    portEXIT_CRITICAL(&log_mux);
}

bool zigbee_debug(bool on)
{
    if (!running)
        return false;
    bool was = debug_on();
    debug_until_us = on ? esp_timer_get_time() + (int64_t)DEBUG_LEASE_S * 1000000 : 0;
    if (was != on)
        ESP_LOGW(TAG, "debug mode %s", on ? "on: commands are not executed" : "off");
    return true;
}

/* ---------------------------------------------------------------- commands: executed outside the Zigbee task,
 * because a command to the unit can take a second (retries) and must not stall the stack */
static void cmd_task(void *arg)
{
    zb_cmd c;
    for (;;) {
        if (xQueueReceive(cmds, &c, portMAX_DELAY) != pdTRUE)
            continue;
        bool dbg = debug_on();
        log_cmd(&c, !dbg);
        if (dbg)
            continue; /* the state task writes the real values back within 5 s */
        device_status s;
        device_get_status(&s);
        if ((c.ep == EP_FAN || c.ep == EP_1F) && s.ext_flow != 0xFFFF) { /* a level ends the Home Assistant control */
            device_set_flow(0xFFFF);
            zb_owns_flow = false;
        }
        switch (c.ep) {
        case EP_FAN: /* fan mode 0 off, 1 low, 2 medium, 3 high (4 "on" and 5 "auto" -> level 2) */
            device_set_level(c.value == 0 ? 0 : c.value <= 3 ? (uint8_t)(c.value + 1) : 3);
            break;
        case EP_1F:
            if (c.value) {
                if (s.level != 1 && s.level <= 4)
                    prev_level = s.level;
                device_set_level(1);
            } else if (s.level == 1) {
                device_set_level(prev_level);
            }
            break;
        case EP_BP_GOAL:
        case EP_BP_DEW:
        case EP_DEMAND: {
            const char *k = c.ep == EP_BP_GOAL ? "bypass_goal" : c.ep == EP_BP_DEW ? "bypass_dew" : "demand";
            ha_action a = {.kind = HA_ACT_UNIT, .ukey = k, .num = c.value ? 1 : 0};
            ha_apply(&a);
            break;
        }
        case EP_BP_TMAX:
        case EP_BP_TMIN: {
            cJSON *o = cJSON_CreateObject(), *u = cJSON_AddObjectToObject(o, "unit");
            cJSON_AddNumberToObject(u, c.ep == EP_BP_TMAX ? "bypass_tmax" : "bypass_tmin", (double)c.f);
            device_setup_apply(o);
            cJSON_Delete(o);
            break;
        }
        case EP_CO2T: {
            int v = (int)(c.f + 0.5f);
            device_demand_co2(v == 1 ? 1 : v < 400 ? 0 : v > 2000 ? 2000 : (uint16_t)v); /* 1 = outdoor level */
            break;
        }
        case EP_HACTRL: /* switch: on = hold the flow running now (like MQTT ha_control), off = the unit again */
            if (c.value && s.ext_flow == 0xFFFF)
                zb_owns_flow = device_set_flow(s.flow_exhaust);
            else if (!c.value && s.ext_flow != 0xFFFF) {
                device_set_flow(0xFFFF);
                zb_owns_flow = false;
            }
            break;
        case EP_KINDLE: /* switch: kindling aid on for the minutes of the setting / off */
            if (P300_KINDLE)
                device_kindle(c.value != 0);
            break;
        case EP_HAFLOW: { /* flow in m3/h: sets it and takes over the control (like MQTT ha_flow) */
            int f = (int)(c.f + 0.5f);
            zb_owns_flow = device_set_flow((uint16_t)(f < 0 ? 0 : f > 400 ? 400 : f));
            break;
        }
        case EP_SUMMER:
        case EP_CAL: {
            ha_action a;
            const char *key = c.ep == EP_SUMMER ? "summer" : "calibrate";
            const char *val = c.ep == EP_SUMMER ? (c.value ? "ON" : "OFF") : "PRESS";
            if ((c.ep == EP_SUMMER || c.value) && ha_command(key, val, strlen(val), &a) && a.kind == HA_ACT_REG)
                device_write_regs(a.reg, &a.value, 1);
            break;
        }
        default:
            break;
        }
    }
}

static esp_err_t action(esp_zb_core_action_callback_id_t id, const void *message)
{
    crumb(0x05000000u | id);
    if (id != ESP_ZB_CORE_SET_ATTR_VALUE_CB_ID)
        return ESP_OK;
    const esp_zb_zcl_set_attr_value_message_t *m = message;
    if (m->info.status != ESP_ZB_ZCL_STATUS_SUCCESS || !m->attribute.data.value)
        return ESP_OK;
    crumb(0x04000000u | (uint32_t)m->info.dst_endpoint << 16 | m->info.cluster);
    zb_cmd c = {m->info.dst_endpoint, *(const uint8_t *)m->attribute.data.value, m->info.cluster, 0};
    bool fan = m->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL && m->attribute.id == ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID;
    bool sw = m->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ON_OFF && m->attribute.id == ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID;
    bool lvl = m->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_LEVEL_CONTROL && m->attribute.id == ESP_ZB_ZCL_ATTR_LEVEL_CONTROL_CURRENT_LEVEL_ID;
    bool ao = m->info.cluster == ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT && m->attribute.id == ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID;
    if (ao) {
        memcpy(&c.f, m->attribute.data.value, sizeof c.f);
        c.value = (uint8_t)(c.f > 255 ? 255 : c.f < 0 ? 0 : c.f);
    }
    (void)lvl; /* no Level Control cluster any more (endpoint 28 was a dimmer until 12.12.2026) */
    if (fan || sw || ao)
        xQueueSend(cmds, &c, 0);
    return ESP_OK;
}

/* ---------------------------------------------------------------- state of the unit -> attributes */
static int16_t sent[16] = {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1}; /* last value per endpoint */
static volatile bool sent_valid;

/* A changed fan mode or switch is also reported to the coordinator at once: not every coordinator configures
 * reporting for them, and then a change at the remote control, in the web UI or by a timer program of the unit did
 * not reach Home Assistant (seen 03.12.2026: HA kept level 1 after level 2 was set over HTTP). */
static void report(uint8_t ep, uint16_t cluster, uint16_t attr)
{
    esp_zb_zcl_report_attr_cmd_t r = {0};
    r.zcl_basic_cmd.dst_addr_u.addr_short = 0x0000; /* coordinator */
    r.zcl_basic_cmd.dst_endpoint = 1;
    r.zcl_basic_cmd.src_endpoint = ep;
    r.address_mode = ESP_ZB_APS_ADDR_MODE_16_ENDP_PRESENT;
    r.clusterID = cluster;
    r.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_CLI;
    r.attributeID = attr;
    crumb(0x03000000u | (uint32_t)ep << 16 | attr);
    esp_zb_zcl_report_attr_cmd_req(&r);
    crumb(0x03800000u | (uint32_t)ep << 16 | attr);
}

static uint8_t report_budget; /* explicit reports left in this cycle of the state task */

static void set_u8(uint8_t ep, uint16_t cluster, uint16_t attr, uint8_t v)
{
    crumb(0x02000000u | __LINE__);
    esp_zb_zcl_set_attribute_val(ep, cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, &v, false);
    if (ep >= 16)
        return;
    /* at most one explicit report per cycle (5 s), none in the first cycle after a (re)join: the stack sends its
     * configured reports then, and a burst of explicit reports on top of them crashed the stack (03.12.2026, after
     * "reconfigure" in ZHA). After the join every endpoint is reported once (sent = -1), then on changes. */
    if (sent[ep] != v && report_budget) {
        report_budget--;
        sent[ep] = v;
        report(ep, cluster, attr);
    }
}

/* ---------------------------------------------------------------- reporting
 * What the coordinator configured is kept by the stack (reporting info). On 03.12.2026, after "reconfigure" in ZHA,
 * the temperatures were reported, but fan mode, switches, flows and rpm never reached Home Assistant. For every
 * published attribute without reporting info the module now sets one up itself, like the esp-zigbee examples
 * (HA_temperature_sensor): report on change to the coordinator and every 15 min. /api/zigbee shows the result.
 * Without reporting info an explicit esp_zb_zcl_report_attr_cmd_req crashed the stack (endpoint 7, 03.12.2026). */
typedef struct {
    uint8_t ep;
    uint16_t cluster, attr;
    uint32_t item;
    uint8_t kind; /* 0 u8, 1 s16/u16, 2 float */
} rep_attr;
/* Reporting by importance (fan, 1F, T1-T4; then humidity / CO2 / PM2.5 of the places from plan_places; then flows,
 * error and the settings). Reports go to the bound destinations only: see the binding table size at esp_zb_init. */
static const rep_attr REP_FIX[] = {
    {EP_FAN, ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL, ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID, ZB_ITEM_FAN, 0},
    {EP_1F, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_1F, 0},
    {EP_T1, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, ZB_ITEM_TEMPS, 1},
    {EP_T1 + 1, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, ZB_ITEM_TEMPS, 1},
    {EP_T1 + 2, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, ZB_ITEM_TEMPS, 1},
    {EP_T1 + 3, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, ZB_ITEM_TEMPS, 1},
};
#define N_REP_FIX (sizeof REP_FIX / sizeof REP_FIX[0])
static const rep_attr REP_CTRL[] = {
    {EP_FLOW, ESP_ZB_ZCL_CLUSTER_ID_FLOW_MEASUREMENT, ESP_ZB_ZCL_ATTR_FLOW_MEASUREMENT_VALUE_ID, ZB_ITEM_FLOWS, 1},
    {EP_FLOW + 1, ESP_ZB_ZCL_CLUSTER_ID_FLOW_MEASUREMENT, ESP_ZB_ZCL_ATTR_FLOW_MEASUREMENT_VALUE_ID, ZB_ITEM_FLOWS, 1},
    {EP_ERR, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, ZB_ITEM_FAULTS, 2},
    {EP_HACTRL, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_HACTRL, 0},
#if P300_KINDLE
    {EP_KINDLE, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_FIREPLACE, 0},
#endif
    {EP_SUMMER, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_SUMMER, 0},
    {EP_DEMAND, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_DEMAND, 0},
    {EP_RPM, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, ZB_ITEM_RPM, 2},
    {EP_RPM + 1, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, ZB_ITEM_RPM, 2},
    {EP_HR, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, ZB_ITEM_HEAT_RECOVERY, 2},
    {EP_HR + 1, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, ZB_ITEM_HEAT_RECOVERY, 2},
    {EP_HAFLOW, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, ZB_ITEM_HACTRL, 2},
    {EP_CO2T, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, ZB_ITEM_DEMAND, 2},
    {EP_BP_GOAL, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_BYPASS, 0},
    {EP_BP_TMAX, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, ZB_ITEM_BYPASS, 2},
    {EP_BP_TMIN, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, ZB_ITEM_BYPASS, 2},
    {EP_BP_DEW, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_BYPASS, 0},
    {EP_CAL, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, ZB_ITEM_CALIBRATE, 0},
    {EP_CALSTATE, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, ZB_ITEM_CALIBRATE, 2},
};
#define N_REP_CTRL (sizeof REP_CTRL / sizeof REP_CTRL[0])
#define N_REP_MAX (N_REP_FIX + 4 * 5 + N_REP_CTRL)
static rep_attr REP[N_REP_MAX]; /* REP_FIX, then humidity / CO2 / PM2.5 of the places T1-T4 (plan_places) */
static size_t n_rep;
typedef struct {
    int8_t state; /* -1 not published, 0 missing, 1 by the coordinator, 2 set up by the module, 3 setup failed */
    uint16_t min, max, dst;
    uint8_t dst_ep;
    int16_t err;    /* esp_err_t of the setup */
    int16_t access; /* access flags of the attribute, -1 = attribute not found */
} rep_state;
static rep_state rep_st[N_REP_MAX];

static void ensure_reporting(void) /* with the Zigbee lock */
{
    /* the coordinator configures only part of it (03.12.2026: not fan mode, flows, rpm, endpoint 7) and the table
     * was then full: set everything up here, in the order of REP */
    esp_zb_zcl_reset_all_reporting_info();
    for (size_t i = 0; i < n_rep; i++) {
        const rep_attr *a = &REP[i];
        rep_state *st = &rep_st[i];
        if (!(items & a->item)) {
            st->state = -1;
            continue;
        }
        esp_zb_zcl_attr_location_info_t loc = {a->ep, a->cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                               ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC, a->attr};
        /* the stack creates fan mode, flow and analog input values without the reporting flag (ZCL: fan mode is not
         * reportable); without it neither the coordinator nor the module can set up reporting */
        esp_zb_zcl_attr_t *at = esp_zb_zcl_get_attribute(a->ep, a->cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, a->attr);
        st->access = at ? at->access : -1;
        if (at && !(at->access & ESP_ZB_ZCL_ATTR_ACCESS_REPORTING))
            at->access |= ESP_ZB_ZCL_ATTR_ACCESS_REPORTING;
        crumb(0x06000000u | (uint32_t)a->ep << 16 | a->cluster);
        esp_zb_zcl_reporting_info_t r = {0};
        r.direction = ESP_ZB_ZCL_CMD_DIRECTION_TO_SRV;
        r.ep = a->ep;
        r.cluster_id = a->cluster;
        r.cluster_role = ESP_ZB_ZCL_CLUSTER_SERVER_ROLE;
        r.attr_id = a->attr;
        r.manuf_code = ESP_ZB_ZCL_ATTR_NON_MANUFACTURER_SPECIFIC;
        r.dst.short_addr = 0x0000; /* coordinator */
        r.dst.endpoint = 1;
        r.dst.profile_id = ESP_ZB_AF_HA_PROFILE_ID;
        bool slow = a->cluster == ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT || a->cluster == ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT ||
                    a->cluster == ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT || a->cluster == ESP_ZB_ZCL_CLUSTER_ID_PM2_5_MEASUREMENT;
        bool rpm = a->ep == EP_RPM || a->ep == EP_RPM + 1 || a->ep == EP_HR || a->ep == EP_HR + 1 ||
                   (a->ep >= EP_VOC && a->ep < EP_NOX + 4); /* gas index: changes slowly */
        uint16_t mn = slow || rpm ? 30 : 5; /* rpm every 5 s flooded the network (ZHA log 10.12.2026) */
        r.u.send_info.min_interval = r.u.send_info.def_min_interval = mn;
        r.u.send_info.max_interval = r.u.send_info.def_max_interval = 900; /* as ZHA: at least every 15 min */
        if (a->kind == 0)
            r.u.send_info.delta.u8 = 1;
        else if (a->kind == 1)
            r.u.send_info.delta.u16 = a->cluster == ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT    ? 50   /* 0.5 degC */
                                      : a->cluster == ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT ? 100 /* 1 %RH */
                                                                                                  : 10; /* 1 m3/h */
        else
            r.u.send_info.delta.f32 = a->cluster == ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT ? 20e-6f /* 20 ppm */
                                      : a->cluster == ESP_ZB_ZCL_CLUSTER_ID_PM2_5_MEASUREMENT        ? 1.0f /* ug/m3 */
                                      : a->cluster == ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT            ? 0.1f /* settings */
                                                                                                    : a->ep == EP_RPM || a->ep == EP_RPM + 1 ? 50.0f /* rpm */
                                      : a->ep >= EP_VOC && a->ep < EP_NOX + 4                          ? 5.0f /* gas index */
                                                                                                    : 1.0f; /* %, codes */
        crumb(0x07000000u | (uint32_t)a->ep << 16 | a->cluster);
        esp_err_t e = esp_zb_zcl_update_reporting_info(&r);
        st->err = (int16_t)e;
        bool ok = e == ESP_OK;
        if (ok)
            esp_zb_zcl_start_attr_reporting(loc);
        st->state = ok ? 2 : 3;
        st->min = mn;
        st->max = 900;
        st->dst = 0;
        st->dst_ep = 1;
    }
}

static void steer(uint8_t mode);
static void reconnect(uint8_t unused);

static void set_attr(uint8_t ep, uint16_t cluster, uint16_t attr, void *v)
{
    crumb(0x02000000u | (uint32_t)ep << 16 | cluster);
    esp_zb_zcl_set_attribute_val(ep, cluster, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, attr, v, false);
}

/* places T1-T4: temperature from the chosen source (setting zigbee_tsrc: 2 bits per point, 0 SHT45 if there is
 * one, else NTC; 1 NTC; 2 measuring point of the unit), humidity, CO2, PM2.5 of the board at that place (with the
 * Zigbee lock); a sensor without a reading for 60 s keeps its last value */
static void update_places(const device_status *s)
{
    int co2_port = device_co2_port();
    uint8_t tsrc = settings()->zigbee_tsrc;
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t ep = (uint8_t)(EP_T1 + i);
        int8_t port = place_port[i];
        node_sht45 h;
        bool hv = port >= 0 && device_node_read((uint8_t)port, NODE_SHT45, &h, sizeof h);
        uint8_t src = (tsrc >> (2 * i)) & 3u;
        int16_t t = (int16_t)0x8000;
        if (src == 0 && hv)
            t = h.t; /* 0.01 degC as in the ZCL */
        else {
            int16_t c10 = src == 2 ? s->t_c10[i] : s->t_ntc_c10[i];
            if (c10 != DEV_T_UNKNOWN)
                t = (int16_t)(c10 * 10);
        }
        if (items & ZB_ITEM_TEMPS)
            set_attr(ep, ESP_ZB_ZCL_CLUSTER_ID_TEMP_MEASUREMENT, ESP_ZB_ZCL_ATTR_TEMP_MEASUREMENT_VALUE_ID, &t);
        if ((place_pub[i] & KB(NODE_SHT45)) && hv) {
            uint16_t rh = h.rh; /* 0.01 %RH as in the ZCL */
            set_attr(ep, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT, ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID, &rh);
        }
        if (place_pub[i] & KB(NODE_SCD41)) {
            node_scd41 v;
            float ppm = -1;
            if (port == co2_port && s->co2_valid)
                ppm = s->co2_ppm; /* corrected value of the control sensor, as the demand control uses it */
            else if (device_node_read((uint8_t)port, NODE_SCD41, &v, sizeof v))
                ppm = v.co2;
            if (ppm >= 0) {
                float f = ppm * 1e-6f; /* ZCL: fraction of one */
                set_attr(ep, ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT,
                         ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID, &f);
            }
        }
        if (place_pub[i] & KB(NODE_SPS30)) {
            node_sps30 v;
            if (device_node_read((uint8_t)port, NODE_SPS30, &v, sizeof v)) {
                float f = v.mc_pm25 / 10.0f; /* ug/m3 */
                set_attr(ep, ESP_ZB_ZCL_CLUSTER_ID_PM2_5_MEASUREMENT, ESP_ZB_ZCL_ATTR_PM2_5_MEASUREMENT_MEASURED_VALUE_ID, &f);
            }
        }
        if (place_pub[i] & KB(NODE_SGP41)) { /* gas index of the module (0 = not yet: nothing sent) */
            node_sgp41 v;
            if (device_node_read((uint8_t)port, NODE_SGP41, &v, sizeof v)) {
                float fv = v.voc_index, fn = v.nox_index;
                if (v.voc_index)
                    set_attr((uint8_t)(EP_VOC + i), ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                             ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, &fv);
                if (v.nox_index)
                    set_attr((uint8_t)(EP_NOX + i), ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                             ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, &fn);
            }
        }
    }
}

/* settings of the AVR and the Home Assistant control -> attributes (with the Zigbee lock) */
static void update_control(const device_status *s)
{
    if (!s->have_demand)
        return;
    if (items & ZB_ITEM_BYPASS) {
        uint8_t g = s->bypass_goal, d = s->bypass_dew;
        float tx = s->bypass_tmax, tn = s->bypass_tmin;
        set_attr(EP_BP_GOAL, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &g);
        set_attr(EP_BP_DEW, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &d);
        set_attr(EP_BP_TMAX, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, &tx);
        set_attr(EP_BP_TMIN, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, &tn);
    }
    if (items & ZB_ITEM_DEMAND) {
        uint8_t d = s->demand_mode;
        float c = s->co2_target;
        set_attr(EP_DEMAND, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &d);
        set_attr(EP_CO2T, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, &c);
    }
    if (items & ZB_ITEM_HACTRL) {
        uint8_t on = s->ext_flow != 0xFFFF;
        float f = on ? s->ext_flow : s->flow_exhaust; /* the number shows the flow running now */
        set_attr(EP_HACTRL, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &on);
        set_attr(EP_HAFLOW, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_OUTPUT, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_PRESENT_VALUE_ID, &f);
    }
    if (items & ZB_ITEM_KINDLE) {
        uint8_t k = s->kindle;
        set_attr(EP_KINDLE, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, &k);
    }
}

static void state_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        /* watchdog: out of the network and no steering for 60 s -> search again. Steering after a failure repeats
         * every 10 s by itself; this catches every path that ends without one (leave, failed rejoin, ...). */
        /* only once the stack runs (11.12.2026: in gateway mode zb_task waited 90 s before starting it, and the
         * scheduler call of the watchdog at 60 s crashed the module) */
        if (stack_up && !joined && esp_timer_get_time() - last_steer_us > 120 * 1000000LL) {
            last_steer_us = esp_timer_get_time();
            n_watchdog++;
            ESP_LOGW(TAG, "not in a network and no search running: again");
            esp_zb_lock_acquire(portMAX_DELAY);
            esp_zb_scheduler_alarm(reconnect, 0, 100);
            esp_zb_lock_release();
        }
        /* Home Assistant control over Zigbee: without the network for 2 min the unit runs on its own again */
        static int64_t lost_us;
        if (joined)
            lost_us = 0;
        else if (!lost_us)
            lost_us = esp_timer_get_time();
        if (zb_owns_flow && lost_us && esp_timer_get_time() - lost_us > 120 * 1000000LL) {
            ESP_LOGW(TAG, "network lost: Home Assistant control ends");
            device_set_flow(0xFFFF);
            zb_owns_flow = false;
        }
        device_status s;
        if (!joined || !device_get_status(&s) || !s.online)
            continue;
        crumb(0x02000000u | __LINE__);
        bool prime = !sent_valid; /* first cycle after a (re)join: remember the values, no explicit reports */
        if (prime)
            memset(sent, 0xFF, sizeof sent);
        /* explicit reports switched off: after "reconfigure" in ZHA the third one since the start crashed the stack
         * inside esp_zb_zcl_report_attr_cmd_req (03.12.2026, twice at endpoint 7, also when spaced 5 s apart; the
         * cause is open). Until then a level set outside HA reaches it only by the reporting the coordinator set up. */
        report_budget = 0;
        (void)prime;
        esp_zb_lock_acquire(portMAX_DELAY);
        if (prime)
            ensure_reporting();
        if ((items & ZB_ITEM_FAN) && s.level <= 4) /* 1F reads "low" */
            set_u8(EP_FAN, ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL, ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID,
                   s.level <= 1 ? s.level : (uint8_t)(s.level - 1));
        if (items & ZB_ITEM_1F)
            set_u8(EP_1F, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, s.level == 1);
        if (items & ZB_ITEM_SUMMER)
            set_u8(EP_SUMMER, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID, s.summer);
        uint16_t f[2] = {(uint16_t)(s.flow_exhaust * 10u), (uint16_t)(s.flow_supply * 10u)}; /* 0.1 m3/h */
        float r[2] = {(float)s.rpm_exhaust, (float)s.rpm_supply};
        for (uint8_t i = 0; i < 2; i++) {
            if (items & ZB_ITEM_FLOWS) {
                crumb(0x02000000u | __LINE__);
                esp_zb_zcl_set_attribute_val((uint8_t)(EP_FLOW + i), ESP_ZB_ZCL_CLUSTER_ID_FLOW_MEASUREMENT,
                                             ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_FLOW_MEASUREMENT_VALUE_ID, &f[i], false);
            }
            if (items & ZB_ITEM_RPM) {
                crumb(0x02000000u | __LINE__);
                esp_zb_zcl_set_attribute_val((uint8_t)(EP_RPM + i), ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                                             ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, &r[i], false);
            }
        }
        int hr[2];
        if ((items & ZB_ITEM_HEAT_RECOVERY) && device_heat_recovery(&s, &hr[0], &hr[1]))
            for (uint8_t i = 0; i < 2; i++) { /* only valid values: otherwise the last one stays */
                float v = (float)hr[i];
                crumb(0x02000000u | __LINE__);
                esp_zb_zcl_set_attribute_val((uint8_t)(EP_HR + i), ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                                             ESP_ZB_ZCL_CLUSTER_SERVER_ROLE, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, &v, false);
            }
        if (items & ZB_ITEM_CALIBRATE)
            set_u8(EP_CAL, ESP_ZB_ZCL_CLUSTER_ID_ON_OFF, ESP_ZB_ZCL_ATTR_ON_OFF_ON_OFF_ID,
                   s.state == P300_ST_CAL_INITIAL || s.state == P300_ST_CAL_WEEKLY);
        float ev[2] = {(float)s.error_code, (float)s.cal_state};
        if (items & ZB_ITEM_FAULTS) {
            crumb(0x02000000u | __LINE__);
            esp_zb_zcl_set_attribute_val(EP_ERR, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                         ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, &ev[0], false);
        }
        if (items & ZB_ITEM_CALIBRATE) {
            crumb(0x02000000u | __LINE__);
            esp_zb_zcl_set_attribute_val(EP_CALSTATE, ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE,
                                         ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, &ev[1], false);
        }
        update_places(&s);
        update_control(&s);
        crumb(0x02000000u | __LINE__);
        sent_valid = true;
        esp_zb_lock_release();
    }
}

/* ---------------------------------------------------------------- endpoints */
static esp_zb_cluster_list_t *base_clusters(void)
{
    esp_zb_cluster_list_t *l = esp_zb_zcl_cluster_list_create();
    esp_zb_basic_cluster_cfg_t bc = {.zcl_version = ESP_ZB_ZCL_BASIC_ZCL_VERSION_DEFAULT_VALUE, .power_source = 0x01 /* mains */};
    esp_zb_attribute_list_t *basic = esp_zb_basic_cluster_create(&bc);
    esp_zb_basic_cluster_add_attr(basic, ESP_ZB_ZCL_ATTR_BASIC_MANUFACTURER_NAME_ID, (void *)"\x04P300");
    esp_zb_basic_cluster_add_attr(basic, ESP_ZB_ZCL_ATTR_BASIC_MODEL_IDENTIFIER_ID, (void *)"\x0AP300-XIAO1");
    esp_zb_cluster_list_add_basic_cluster(l, basic, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    esp_zb_identify_cluster_cfg_t ic = {.identify_time = 0};
    esp_zb_cluster_list_add_identify_cluster(l, esp_zb_identify_cluster_create(&ic), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    return l;
}

static void add_ep(esp_zb_ep_list_t *eps, esp_zb_cluster_list_t *l, uint8_t ep, uint16_t device_id)
{
    esp_zb_endpoint_config_t c = {.endpoint = ep, .app_profile_id = ESP_ZB_AF_HA_PROFILE_ID, .app_device_id = device_id,
                                  .app_device_version = 0};
    esp_zb_ep_list_add_ep(eps, l, c);
}

static void add_switch(esp_zb_ep_list_t *eps, uint8_t ep)
{
    esp_zb_cluster_list_t *l = base_clusters();
    esp_zb_on_off_cluster_cfg_t oc = {.on_off = false};
    esp_zb_cluster_list_add_on_off_cluster(l, esp_zb_on_off_cluster_create(&oc), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    add_ep(eps, l, ep, ESP_ZB_HA_ON_OFF_OUTPUT_DEVICE_ID);
}

/* Device_annce 30 s after a join: zigpy re-interviews a known device on every announce, but the one right after the
 * join failed twice (05./06.12.2026, Node_Desc_req not delivered while the join was still settling), so ZHA kept the
 * old endpoint list and never learned endpoints 13-16. Later the module answers, and the second announce works. */
static uint32_t n_announce;
static void announce(uint8_t arg)
{
    (void)arg;
    if (!joined)
        return;
    n_announce++;
    ESP_LOGI(TAG, "device announce");
    esp_zb_zdo_device_announcement_req();
}

bool zigbee_announce(void)
{
    if (!running || !joined)
        return false;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_scheduler_alarm(announce, 0, 100);
    esp_zb_lock_release();
    return true;
}

static void steer(uint8_t mode)
{
    last_steer_us = esp_timer_get_time();
    n_steer++;
    esp_zb_bdb_start_top_level_commissioning(mode);
}

/* Back into the network (11.12.2026): a module that was in a network rejoins it (BDB initialization = rejoin with the
 * stored network key, works without the pairing mode of the coordinator), with a growing pause (2 s ... 60 s), e.g.
 * while the parent (repeater) is out of reach. Before, a failed rejoin after a restart switched to network steering,
 * which only finds a network in pairing mode: the module stayed out until the network was opened by chance.
 * A factory-new module searches an open network (steering). Runs in the Zigbee context (scheduler alarm). */
static uint32_t rejoin_pause_ms = 2000;
static void reconnect(uint8_t unused)
{
    (void)unused;
    if (esp_zb_bdb_is_factory_new()) {
        steer(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        return;
    }
    last_steer_us = esp_timer_get_time();
    n_rejoin++;
    esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
}

static void reconnect_later(void)
{
    esp_zb_scheduler_alarm(reconnect, 0, rejoin_pause_ms);
    rejoin_pause_ms = rejoin_pause_ms >= 30000 ? 60000 : rejoin_pause_ms * 2;
}

void esp_zb_app_signal_handler(esp_zb_app_signal_t *sig)
{
    esp_zb_app_signal_type_t type = *sig->p_app_signal;
    esp_err_t st = sig->esp_err_status;
    crumb(0x01000000u | (uint32_t)type << 8 | (uint8_t)st);
    if (type != ESP_ZB_COMMON_SIGNAL_CAN_SLEEP)
        log_sig((uint8_t)type, st);
    switch (type) {
    case ESP_ZB_ZDO_SIGNAL_SKIP_STARTUP:
        stack_up = true; /* from here on the scheduler may be used (watchdog in state_task) */
        esp_zb_bdb_start_top_level_commissioning(ESP_ZB_BDB_MODE_INITIALIZATION);
        break;
    case ESP_ZB_BDB_SIGNAL_DEVICE_FIRST_START:
    case ESP_ZB_BDB_SIGNAL_DEVICE_REBOOT:
        if (st == ESP_OK && !esp_zb_bdb_is_factory_new()) {
            joined = true;
            sent_valid = false;
            n_join++;
            rejoin_pause_ms = 2000;
            esp_zb_scheduler_alarm(announce, 0, 30000);
            ESP_LOGI(TAG, "rejoined, channel %d", esp_zb_get_current_channel());
        } else if (esp_zb_bdb_is_factory_new()) {
            steer(ESP_ZB_BDB_MODE_NETWORK_STEERING);
        } else { /* rejoin failed (parent out of reach): try the rejoin again, not steering */
            ESP_LOGW(TAG, "rejoin failed (%s), again in %lu s", esp_err_to_name(st), (unsigned long)(rejoin_pause_ms / 1000));
            reconnect_later();
        }
        break;
    case ESP_ZB_BDB_SIGNAL_STEERING:
        if (st == ESP_OK) {
            joined = true;
            sent_valid = false;
            n_join++;
            rejoin_pause_ms = 2000;
            esp_zb_scheduler_alarm(announce, 0, 30000);
            ESP_LOGI(TAG, "joined, channel %d, PAN 0x%04x", esp_zb_get_current_channel(), esp_zb_get_pan_id());
        } else if (esp_zb_bdb_is_factory_new()) { /* no open network found: try again every 10 s (pairing mode) */
            joined = false;
            esp_zb_scheduler_alarm(steer, ESP_ZB_BDB_MODE_NETWORK_STEERING, 10000);
        } else {
            joined = false;
            reconnect_later();
        }
        break;
    case ESP_ZB_ZDO_SIGNAL_LEAVE: {
        /* before 06.12.2026 only joined = false: after a leave without rejoin the module never searched again */
        joined = false;
        n_leave++;
        const esp_zb_zdo_signal_leave_params_t *p = esp_zb_app_signal_get_params(sig->p_app_signal);
        ESP_LOGW(TAG, "left the network (%s)", p && p->leave_type == ESP_ZB_NWK_LEAVE_TYPE_REJOIN ? "rejoin" : "reset");
        if (!p || p->leave_type == ESP_ZB_NWK_LEAVE_TYPE_RESET) /* removed by the coordinator: factory new, search */
            esp_zb_scheduler_alarm(steer, ESP_ZB_BDB_MODE_NETWORK_STEERING, 1000);
        break;
    }
    default:
        break;
    }
}

/* What the endpoints T1-T4 carry besides the temperature: humidity, CO2, PM2.5 of the board at that place (AVR
 * setting sensor_map). Fixed at start, because the endpoints cannot change while the stack runs: waits up to 30 s
 * for the sensor presence and the map of the AVR. A board moved later needs a restart and "Reconfigure" in ZHA. */
static void plan_places(void)
{
    memcpy(REP, REP_FIX, sizeof REP_FIX);
    n_rep = N_REP_FIX;
    for (uint8_t i = 0; i < 4; i++)
        place_port[i] = -1;
    uint8_t want = (uint8_t)((items & ZB_ITEM_AIR ? KB(NODE_SHT45) : 0) | (items & ZB_ITEM_CO2 ? KB(NODE_SCD41) : 0) |
                             (items & ZB_ITEM_PM ? KB(NODE_SPS30) : 0) | (items & ZB_ITEM_GAS ? KB(NODE_SGP41) : 0));
    int32_t map = 0, view;
    /* up to 90 s: after a firmware update the AVR is flashed first (10.12.2026: 30 s were too short once) */
    bool avr = !strcmp(device_mode(), "avr"); /* gateway: no sensor map, nothing to wait for */
    for (int t = 0; t < 90 && avr && (items & ZB_ITEM_TEMPS) && (device_node_kinds(0) < 0 || !device_sensor_map(&map, &view)); t++)
        vTaskDelay(pdMS_TO_TICKS(1000));
    if (!(items & ZB_ITEM_TEMPS) || !device_sensor_map(&map, &view)) {
        memcpy(&REP[n_rep], REP_CTRL, sizeof REP_CTRL);
        n_rep += N_REP_CTRL;
        return;
    }
    for (uint8_t i = 0; i < 4; i++) {
        for (uint8_t p = 0; p < NODE_PORTS && place_port[i] < 0; p++)
            if (SMAP_LOC(map, p) == i + 1 && device_node_kinds(p) > 0)
                place_port[i] = (int8_t)p;
        int k = place_port[i] >= 0 ? device_node_kinds((uint8_t)place_port[i]) : 0;
        place_pub[i] = k > 0 ? (uint8_t)(k & want) : 0;
        uint8_t ep = (uint8_t)(EP_T1 + i);
        if (place_pub[i] & KB(NODE_SHT45))
            REP[n_rep++] = (rep_attr){ep, ESP_ZB_ZCL_CLUSTER_ID_REL_HUMIDITY_MEASUREMENT,
                                      ESP_ZB_ZCL_ATTR_REL_HUMIDITY_MEASUREMENT_VALUE_ID, ZB_ITEM_AIR, 1};
        if (place_pub[i] & KB(NODE_SCD41))
            REP[n_rep++] = (rep_attr){ep, ESP_ZB_ZCL_CLUSTER_ID_CARBON_DIOXIDE_MEASUREMENT,
                                      ESP_ZB_ZCL_ATTR_CARBON_DIOXIDE_MEASUREMENT_MEASURED_VALUE_ID, ZB_ITEM_CO2, 2};
        if (place_pub[i] & KB(NODE_SPS30))
            REP[n_rep++] = (rep_attr){ep, ESP_ZB_ZCL_CLUSTER_ID_PM2_5_MEASUREMENT,
                                      ESP_ZB_ZCL_ATTR_PM2_5_MEASUREMENT_MEASURED_VALUE_ID, ZB_ITEM_PM, 2};
        if (place_pub[i] & KB(NODE_SGP41))
            for (uint8_t g = 0; g < 2; g++)
                REP[n_rep++] = (rep_attr){(uint8_t)((g ? EP_NOX : EP_VOC) + i), ESP_ZB_ZCL_CLUSTER_ID_ANALOG_INPUT,
                                          ESP_ZB_ZCL_ATTR_ANALOG_INPUT_PRESENT_VALUE_ID, ZB_ITEM_GAS, 2};
    }
    memcpy(&REP[n_rep], REP_CTRL, sizeof REP_CTRL);
    n_rep += N_REP_CTRL;
    ESP_LOGI(TAG, "places T1-T4: ports %d %d %d %d, kinds %u %u %u %u", place_port[0], place_port[1], place_port[2],
             place_port[3], place_pub[0], place_pub[1], place_pub[2], place_pub[3]);
}

/* T1-T4 with the clusters of their place */
static void add_places(esp_zb_ep_list_t *eps)
{
    for (uint8_t i = 0; i < 4; i++) {
        esp_zb_cluster_list_t *l = base_clusters();
        esp_zb_temperature_meas_cluster_cfg_t tc = {.measured_value = (int16_t)0x8000, .min_value = -4000, .max_value = 8000};
        esp_zb_cluster_list_add_temperature_meas_cluster(l, esp_zb_temperature_meas_cluster_create(&tc),
                                                         ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
        if (place_pub[i] & KB(NODE_SHT45)) {
            esp_zb_humidity_meas_cluster_cfg_t hc = {.measured_value = 0xFFFF, .min_value = 0, .max_value = 10000};
            esp_zb_cluster_list_add_humidity_meas_cluster(l, esp_zb_humidity_meas_cluster_create(&hc),
                                                          ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
        }
        if (place_pub[i] & KB(NODE_SCD41)) {
            esp_zb_carbon_dioxide_measurement_cluster_cfg_t cc = {.measured_value = 0, .min_measured_value = 0,
                                                                  .max_measured_value = 40000e-6f}; /* SCD41: 0-40000 ppm */
            esp_zb_cluster_list_add_carbon_dioxide_measurement_cluster(l, esp_zb_carbon_dioxide_measurement_cluster_create(&cc),
                                                                       ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
        }
        if (place_pub[i] & KB(NODE_SPS30)) {
            esp_zb_pm2_5_measurement_cluster_cfg_t pc = {.measured_value = 0, .min_measured_value = 0,
                                                        .max_measured_value = 1000}; /* SPS30: 0-1000 ug/m3 */
            esp_zb_cluster_list_add_pm2_5_measurement_cluster(l, esp_zb_pm2_5_measurement_cluster_create(&pc),
                                                              ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
        }
        add_ep(eps, l, (uint8_t)(EP_T1 + i), ESP_ZB_HA_TEMPERATURE_SENSOR_DEVICE_ID);
        /* VOC / NOx index of the SGP41 (no ZCL cluster for a gas index): one Analog Input endpoint each, like the rpm */
        static const char *const GD[2][4] = {{"\x0B" "VOC index 1", "\x0B" "VOC index 2", "\x0B" "VOC index 3",
                                              "\x0B" "VOC index 4"},
                                             {"\x0B" "NOx index 1", "\x0B" "NOx index 2", "\x0B" "NOx index 3",
                                              "\x0B" "NOx index 4"}};
        for (uint8_t g = 0; (place_pub[i] & KB(NODE_SGP41)) && g < 2; g++) {
            esp_zb_cluster_list_t *gl = base_clusters();
            esp_zb_analog_input_cluster_cfg_t ac = {.out_of_service = false, .present_value = 0, .status_flags = 0};
            esp_zb_attribute_list_t *ai = esp_zb_analog_input_cluster_create(&ac);
            uint16_t unit = 95; /* BACnet engineering unit: no units */
            esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_ENGINEERING_UNITS_ID, &unit);
            esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_DESCRIPTION_ID, (void *)GD[g][i]);
            esp_zb_cluster_list_add_analog_input_cluster(gl, ai, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
            add_ep(eps, gl, (uint8_t)((g ? EP_NOX : EP_VOC) + i), ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID);
        }
    }
}

/* settable number (ZHA: number entity): Analog Output with range, step, unit (BACnet) and name */
static void add_number(esp_zb_ep_list_t *eps, uint8_t ep, float mn, float mx, float step, uint16_t unit, const char *desc)
{
    esp_zb_cluster_list_t *l = base_clusters();
    esp_zb_analog_output_cluster_cfg_t ac = {.out_of_service = false, .present_value = mn, .status_flags = 0};
    esp_zb_attribute_list_t *ao = esp_zb_analog_output_cluster_create(&ac);
    esp_zb_analog_output_cluster_add_attr(ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_MIN_PRESENT_VALUE_ID, &mn);
    esp_zb_analog_output_cluster_add_attr(ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_MAX_PRESENT_VALUE_ID, &mx);
    esp_zb_analog_output_cluster_add_attr(ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_RESOLUTION_ID, &step);
    esp_zb_analog_output_cluster_add_attr(ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_ENGINEERING_UNITS_ID, &unit);
    esp_zb_analog_output_cluster_add_attr(ao, ESP_ZB_ZCL_ATTR_ANALOG_OUTPUT_DESCRIPTION_ID, (void *)desc);
    esp_zb_cluster_list_add_analog_output_cluster(l, ao, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
    add_ep(eps, l, ep, ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID);
}

static void zb_task(void *arg)
{
    plan_places();
    esp_zb_cfg_t cfg = {.esp_zb_role = ESP_ZB_DEVICE_TYPE_ED,
                        .install_code_policy = false,
                        .nwk_cfg.zed_cfg = {.ed_timeout = ESP_ZB_ED_AGING_TIMEOUT_64MIN, .keep_alive = 3000}};
    /* the binding table of the stack holds 16 entries by default; with ~35 reporting clusters the binds of the humidity
     * and CO2 failed at the ZHA reconfigure (10.12.2026: "zha_channel_bind ... success: false"), so they were never
     * reported */
    esp_zb_aps_src_binding_table_size_set(64);
    esp_zb_aps_dst_binding_table_size_set(64);
    /* I/O buffers 80 -> 120 (12.12.2026): brightness and then off at the Home Assistant dimmer (EP 28) crashed the
     * stack twice, assertion zcl_continuous_value_change_commands.c:91 = no free buffer for the next step of the level
     * transition (coredump, zb_buf_get_out() == 0). As end device behind a weak link the reports of ~35 attributes
     * wait in buffers until the parent polls. 160 buffers and a scheduler queue of 160 took 20 KB and let the lowest
     * free heap fall to 15 KB (TLS of HTTPS/MQTT needs its share): 120, scheduler queue at the default. */
    esp_zb_io_buffer_size_set(120);
    esp_zb_init(&cfg);
    esp_zb_aps_data_indication_handler_register(aps_ind);
    esp_zb_ep_list_t *eps = esp_zb_ep_list_create();
    if (items & ZB_ITEM_FAN) {
        esp_zb_cluster_list_t *l = base_clusters();
        /* built by hand: esp_zb_fan_control_cluster_create() makes the fan mode not reportable (as in the ZCL), then
         * the endpoint gets no reporting slot and a level set outside Home Assistant never reaches it */
        esp_zb_attribute_list_t *fan = esp_zb_zcl_attr_list_create(ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL);
        uint8_t mode = 0, seq = 0; /* sequence 0: low / medium / high */
        esp_zb_cluster_add_attr(fan, ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL, ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_ID,
                                ESP_ZB_ZCL_ATTR_TYPE_8BIT_ENUM,
                                ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE | ESP_ZB_ZCL_ATTR_ACCESS_REPORTING, &mode);
        esp_zb_cluster_add_attr(fan, ESP_ZB_ZCL_CLUSTER_ID_FAN_CONTROL, ESP_ZB_ZCL_ATTR_FAN_CONTROL_FAN_MODE_SEQUENCE_ID,
                                ESP_ZB_ZCL_ATTR_TYPE_8BIT_ENUM, ESP_ZB_ZCL_ATTR_ACCESS_READ_WRITE, &seq);
        esp_zb_cluster_list_add_fan_control_cluster(l, fan, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
        add_ep(eps, l, EP_FAN, ESP_ZB_HA_HEATING_COOLING_UNIT_DEVICE_ID);
    }
    if (items & ZB_ITEM_1F)
        add_switch(eps, EP_1F);
    if (items & ZB_ITEM_TEMPS)
        add_places(eps);
    if (items & ZB_ITEM_SUMMER)
        add_switch(eps, EP_SUMMER);
    if (items & ZB_ITEM_CALIBRATE)
        add_switch(eps, EP_CAL);
    for (uint8_t i = 0; i < 2 && (items & ZB_ITEM_FLOWS); i++) {
        esp_zb_cluster_list_t *l = base_clusters();
        esp_zb_flow_meas_cluster_cfg_t fc = {.measured_value = 0, .min_value = 0, .max_value = 10000};
        esp_zb_cluster_list_add_flow_meas_cluster(l, esp_zb_flow_meas_cluster_create(&fc), ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
        add_ep(eps, l, (uint8_t)(EP_FLOW + i), ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID);
    }
    if (items & ZB_ITEM_RPM)
        for (uint8_t i = 0; i < 2; i++) {
            esp_zb_cluster_list_t *l = base_clusters();
            esp_zb_analog_input_cluster_cfg_t ac = {.out_of_service = false, .present_value = 0, .status_flags = 0};
            esp_zb_attribute_list_t *ai = esp_zb_analog_input_cluster_create(&ac);
            uint16_t unit = 104; /* BACnet engineering unit: revolutions per minute */
            esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_ENGINEERING_UNITS_ID, &unit);
            esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_DESCRIPTION_ID,
                                                 (void *)(i ? "\x0E" "fan supply rpm" : "\x0F" "fan extract rpm"));
            esp_zb_cluster_list_add_analog_input_cluster(l, ai, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
            add_ep(eps, l, (uint8_t)(EP_RPM + i), ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID);
        }
    if (items & ZB_ITEM_HEAT_RECOVERY)
        for (uint8_t i = 0; i < 2; i++) {
            esp_zb_cluster_list_t *l = base_clusters();
            esp_zb_analog_input_cluster_cfg_t ac = {.out_of_service = false, .present_value = 0, .status_flags = 0};
            esp_zb_attribute_list_t *ai = esp_zb_analog_input_cluster_create(&ac);
            uint16_t unit = 98; /* BACnet engineering unit: percent */
            esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_ENGINEERING_UNITS_ID, &unit);
            esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_DESCRIPTION_ID,
                                                 (void *)(i ? "\x15" "heat recovery extract" : "\x14" "heat recovery supply"));
            esp_zb_cluster_list_add_analog_input_cluster(l, ai, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
            add_ep(eps, l, (uint8_t)(EP_HR + i), ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID);
        }
    /* error code and calibration state as plain Analog Inputs (no unit): show up in ZHA without a quirk */
    for (uint8_t i = 0; i < 2; i++) {
        if (!(items & (i ? ZB_ITEM_CALIBRATE : ZB_ITEM_FAULTS)))
            continue;
        esp_zb_cluster_list_t *l = base_clusters();
        esp_zb_analog_input_cluster_cfg_t ac = {.out_of_service = false, .present_value = 0, .status_flags = 0};
        esp_zb_attribute_list_t *ai = esp_zb_analog_input_cluster_create(&ac);
        uint16_t unit = 95; /* BACnet engineering unit: no units */
        esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_ENGINEERING_UNITS_ID, &unit);
        esp_zb_analog_input_cluster_add_attr(ai, ESP_ZB_ZCL_ATTR_ANALOG_INPUT_DESCRIPTION_ID,
                                             (void *)(i ? "\x11" "calibration state" : "\x0A" "error code"));
        esp_zb_cluster_list_add_analog_input_cluster(l, ai, ESP_ZB_ZCL_CLUSTER_SERVER_ROLE);
        add_ep(eps, l, i ? EP_CALSTATE : EP_ERR, ESP_ZB_HA_SIMPLE_SENSOR_DEVICE_ID);
    }
    if (items & ZB_ITEM_BYPASS) { /* on = goal warm; T max / T min in degC (BACnet unit 62) */
        add_switch(eps, EP_BP_GOAL);
        add_number(eps, EP_BP_TMAX, 15, 35, 0.5f, 62, "\x0D" "bypass T max");
        add_number(eps, EP_BP_TMIN, 5, 25, 0.5f, 62, "\x0D" "bypass T min");
        add_switch(eps, EP_BP_DEW);
    }
    if (items & ZB_ITEM_DEMAND) { /* demand mode, CO2 target (ppm, BACnet unit 96; 0 = off) */
        add_switch(eps, EP_DEMAND);
        add_number(eps, EP_CO2T, 0, 2000, 10, 96, "\x0A" "CO2 target");
    }
    /* Home Assistant control: switch + flow number (m3/h, BACnet unit 135). Until 12.12.2026 a dimmer (On/Off + Level
     * Control): the level transitions of the stack (zcl_continuous_value_change_commands.c) crashed it on brightness
     * and then off, three times (assertion :91 out of buffers, then a jump to 0x04020500 from
     * zb_zcl_cvc_next_step_alarm); without the Level Control cluster there are no transitions. */
    if (items & ZB_ITEM_HACTRL) {
        add_switch(eps, EP_HACTRL);
        add_number(eps, EP_HAFLOW, 0, 400, 5, 135, "\x0F" "flow HA control");
    }
    if (items & ZB_ITEM_KINDLE) /* kindling aid (user 13.12.2026), optional */
        add_switch(eps, EP_KINDLE);
    esp_zb_device_register(eps);
    esp_zb_core_action_handler_register(action);
    esp_zb_set_primary_network_channel_set(ESP_ZB_TRANSCEIVER_ALL_CHANNELS_MASK);
    ESP_ERROR_CHECK(esp_zb_start(false));
    esp_zb_stack_main_loop();
}

void zigbee_start(void)
{
    items = settings()->zigbee_items & ZB_ITEM_IMPLEMENTED;
    if (strcmp(device_mode(), "avr"))
        items &= ~ZB_ITEM_AVR_ONLY; /* gateway: no sensor ports, no settings of the AVR */
    if (!settings()->zigbee || !items)
        return;
    cmds = xQueueCreate(8, sizeof(zb_cmd));
    last_steer_us = esp_timer_get_time(); /* the watchdog waits for the first start of the stack */

    esp_coex_wifi_i154_enable(); /* Wi-Fi and 802.15.4 share the one radio of the ESP32-C6 */
    esp_zb_platform_config_t pc = {.radio_config = {.radio_mode = ZB_RADIO_MODE_NATIVE},
                                   .host_config = {.host_connection_mode = ZB_HOST_CONNECTION_MODE_NONE}};
    ESP_ERROR_CHECK(esp_zb_platform_config(&pc));
    running = true;
    xTaskCreate(zb_task, "zigbee", 6144, NULL, 5, NULL);
    xTaskCreate(cmd_task, "zb_cmd", 4096, NULL, 4, NULL);
    xTaskCreate(state_task, "zb_state", 4096, NULL, 3, NULL);
    ESP_LOGI(TAG, "end device started, items 0x%08lx", (unsigned long)items);
}

static void do_leave(uint8_t arg)
{
    (void)arg;
    esp_zb_factory_reset(); /* erases the network data and restarts the module: it then searches a network again */
}

bool zigbee_leave(void)
{
    if (!running)
        return false;
    esp_zb_lock_acquire(portMAX_DELAY);
    esp_zb_scheduler_alarm(do_leave, 0, 100);
    esp_zb_lock_release();
    return true;
}

size_t zigbee_json(char *buf, size_t max)
{
    int n = snprintf(buf, max,
                     "{\"built\":true,\"enabled\":%s,\"joined\":%s,\"channel\":%d,\"implemented\":%u,\"items\":%u,"
                     "\"debug\":%s,\"uptime\":%lu,\"short\":%u,\"steer\":%lu,\"joins\":%lu,\"leaves\":%lu,"
                     "\"watchdog\":%lu,\"rejoin\":%lu,\"announce\":%lu,\"reporting\":[",
                     running ? "true" : "false", joined ? "true" : "false", joined ? esp_zb_get_current_channel() : 0,
                     (unsigned)ZB_ITEM_IMPLEMENTED, (unsigned)items, debug_on() ? "true" : "false",
                     (unsigned long)(esp_timer_get_time() / 1000000), joined ? esp_zb_get_short_address() : 0xFFFFu,
                     (unsigned long)n_steer, (unsigned long)n_join, (unsigned long)n_leave, (unsigned long)n_watchdog, (unsigned long)n_rejoin, (unsigned long)n_announce);
    if (n < 0 || (size_t)n >= max)
        return 0;
    size_t o = (size_t)n;
    for (size_t i = 0; i < n_rep && o + 60 < max; i++) /* reporting: [ep, cluster, state, min, max, dst, dst ep, error, access] */
        o += (size_t)snprintf(buf + o, max - o, "%s[%u,%u,%d,%u,%u,%u,%u,%d,%d]", i ? "," : "", REP[i].ep,
                              REP[i].cluster, rep_st[i].state, rep_st[i].min, rep_st[i].max, rep_st[i].dst,
                              rep_st[i].dst_ep, rep_st[i].err, rep_st[i].access);
    if (o + 20 >= max)
        return 0;
    o += (size_t)snprintf(buf + o, max - o, "],\"signals\":["); /* [seconds since start, signal type, esp_err_t], newest first */
    zb_sig sg[SIG_N];
    uint8_t scnt, snext;
    portENTER_CRITICAL(&log_mux);
    memcpy(sg, sig_, sizeof sg);
    scnt = sig_count;
    snext = sig_next;
    portEXIT_CRITICAL(&log_mux);
    for (uint8_t i = 0; i < scnt && o + 40 < max; i++) {
        const zb_sig *e = &sg[(snext + SIG_N - 1 - i) % SIG_N];
        o += (size_t)snprintf(buf + o, max - o, "%s[%lu,%u,%d]", i ? "," : "", (unsigned long)e->t, e->type, e->st);
    }
    if (o + 10 >= max)
        return 0;
    o += (size_t)snprintf(buf + o, max - o, "],\"log\":[");
    zb_log l[LOG_N];
    uint8_t cnt, next;
    portENTER_CRITICAL(&log_mux);
    memcpy(l, log_, sizeof l);
    cnt = log_count;
    next = log_next;
    portEXIT_CRITICAL(&log_mux);
    for (uint8_t i = 0; i < cnt; i++) { /* newest first */
        const zb_log *e = &l[(next + LOG_N - 1 - i) % LOG_N];
        n = snprintf(buf + o, max - o, "%s{\"t\":%lu,\"ep\":%u,\"value\":%u,\"done\":%s}", i ? "," : "",
                     (unsigned long)e->t, e->ep, e->value, e->done ? "true" : "false");
        if (n < 0 || (size_t)n + 3 >= max - o)
            break;
        o += (size_t)n;
    }
    o += (size_t)snprintf(buf + o, max - o, "]}");
    return o < max ? o : 0;
}

#endif
