#include "mqtt.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "device.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "air.h"
#include "cJSON.h"
#include "ha.h"
#include "maint.h"
#include "mqtt_client.h"
#include "net.h"
#include "settings.h"
#include "update.h"

static const char *TAG = "mqtt";
static esp_mqtt_client_handle_t client;
static volatile bool connected;
static char root[24], avail[48], last_state[1400];
/* availability follows the unit, not only the broker connection (11.12.2026): in gateway mode the original can be
 * switched off while the XIAO runs on its own supply; Home Assistant then shows the entities as unavailable instead
 * of the last values. -1 = not yet published on this connection */
static int avail_sent = -1;
static volatile bool resend;

bool mqtt_connected(void) { return connected; }

static void discovery(void)
{
    const app_settings *s = settings();
    bool avr = !strcmp(device_mode(), "avr");
    ha_device d = {s->ha_prefix, root, s->name, esp_app_get_description()->version,
                   avr ? "P300 V4 mainboard" : "P300 gateway", avr};
    char topic[160];
    char *payload = malloc(1600);
    if (!payload)
        return;
    for (int i = 0; i < ha_entity_count(); i++)
        if (ha_discovery(&d, i, topic, sizeof topic, payload, 1600))
            esp_mqtt_client_publish(client, topic, payload, 0, 1, 1);
    free(payload);
}

void mqtt_state_changed(void)
{
    last_state[0] = 0;
    resend = true;
}

void mqtt_publish_update(void)
{
    if (!connected)
        return;
    char b[200], topic[48];
    update_ha_json(b, sizeof b);
    snprintf(topic, sizeof topic, "%s/update", root);
    esp_mqtt_client_publish(client, topic, b, 0, 1, 1);
}

static void on_command(const char *topic, int tlen, const char *data, int dlen)
{
    char t[96];
    if (tlen <= 0 || tlen >= (int)sizeof t)
        return;
    memcpy(t, topic, (size_t)tlen);
    t[tlen] = 0;
    char prefix[40];
    snprintf(prefix, sizeof prefix, "%s/set/", root);
    if (strncmp(t, prefix, strlen(prefix)))
        return;
    ha_action a;
    if (!ha_command(t + strlen(prefix), data, (size_t)dlen, &a)) {
        ESP_LOGW(TAG, "ignored command %s", t);
        return;
    }
    bool ok = a.kind == HA_ACT_INSTALL_UPDATE ? update_install_async() : ha_apply(&a);
    if (!ok)
        ESP_LOGW(TAG, "command %s not accepted by the unit", t);
    resend = true;
}

bool ha_apply(const ha_action *a)
{
    switch (a->kind) {
    case HA_ACT_LEVEL: {
        device_status s;
        if (device_get_status(&s) && s.have_demand && s.ext_flow != 0xFFFF)
            device_set_flow(0xFFFF); /* a level chosen in Home Assistant ends its flow control */
        return device_set_level(a->value);
    }
    case HA_ACT_REG: return device_write_regs(a->reg, &a->value, 1);
    case HA_ACT_CO2_FRC: return device_co2_frc(0);
    case HA_ACT_CTRL: return device_ctrl_func((uint8_t)a->reg, a->value);
    case HA_ACT_CO2_TARGET: return device_demand_co2((uint16_t)a->num);
    case HA_ACT_KINDLE: return device_kindle(a->value != 0);
    case HA_ACT_FLOW: {
        int32_t f = a->num;
        if (f < 0) {
            device_status s;
            if (!device_get_status(&s) || !s.online)
                return false;
            f = s.flow_exhaust;
        }
        return device_set_flow((uint16_t)f);
    }
    case HA_ACT_UNIT: {
        cJSON *o = cJSON_CreateObject(), *u = cJSON_AddObjectToObject(o, "unit");
        cJSON_AddNumberToObject(u, a->ukey, a->num);
        const char *err = device_setup_apply(o);
        cJSON_Delete(o);
        return !err;
    }
    default: return false;
    }
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_mqtt_event_handle_t e = data;
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED: {
        connected = true;
        ESP_LOGI(TAG, "connected");
        char sub[40];
        snprintf(sub, sizeof sub, "%s/set/+", root);
        esp_mqtt_client_subscribe(client, sub, 1);
        discovery();
        avail_sent = -1; /* published by the state task with the state of the unit */
        last_state[0] = 0; /* publish the full state again */
        mqtt_publish_update();
        break;
    }
    case MQTT_EVENT_DISCONNECTED:
        connected = false;
        break;
    case MQTT_EVENT_DATA:
        on_command(e->topic, e->topic_len, e->data, e->data_len);
        break;
    default:
        break;
    }
}

static void state_task(void *arg)
{
    char topic[40], b[1400];
    snprintf(topic, sizeof topic, "%s/state", root);
    TickType_t last_full = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(resend ? 1500 : 5000));
        resend = false;
        if (!connected)
            continue;
        device_status s;
        bool unit = device_get_status(&s) && s.online;
        if (avail_sent != unit) {
            esp_mqtt_client_publish(client, avail, unit ? "online" : "offline", 0, 1, 1);
            avail_sent = unit;
            last_state[0] = 0;
        }
        char next[MAINT_NAME];
        ha_extra x = {maint_due(next, sizeof next), next};
        if (!ha_state_json(&s, &x, b, sizeof b))
            continue;
        TickType_t now = xTaskGetTickCount();
        if (strcmp(b, last_state) || now - last_full > pdMS_TO_TICKS(60000)) {
            esp_mqtt_client_publish(client, topic, b, 0, 0, 0);
            snprintf(last_state, sizeof last_state, "%s", b);
            last_full = now;
        }
        static TickType_t last_air;
        if (!strcmp(device_mode(), "avr") && now - last_air > pdMS_TO_TICKS(30000)) { /* sensor ports (air.h) */
            char *a = malloc(1800), at[48];
            size_t n = a ? air_json(a, 1800) : 0;
            if (n) {
                a[n] = 0;
                snprintf(at, sizeof at, "%s/air", root);
                esp_mqtt_client_publish(client, at, a, (int)n, 0, 0);
                last_air = now;
            }
            free(a);
        }
    }
}

void mqtt_start(void)
{
    const app_settings *s = settings();
    if (!s->mqtt_uri[0])
        return;
    snprintf(root, sizeof root, "%s", net_node_id());
    snprintf(avail, sizeof avail, "%s/availability", root);
    esp_mqtt_client_config_t c = {
        .broker.address.uri = s->mqtt_uri,
        .broker.verification.crt_bundle_attach = esp_crt_bundle_attach,
        .credentials.username = s->mqtt_user[0] ? s->mqtt_user : NULL,
        .credentials.authentication.password = s->mqtt_pass[0] ? s->mqtt_pass : NULL,
        .credentials.client_id = root,
        .session.last_will = {.topic = avail, .msg = "offline", .qos = 1, .retain = 1},
        .buffer.size = 2048,
    };
    client = esp_mqtt_client_init(&c);
    if (!client) {
        ESP_LOGE(TAG, "invalid MQTT settings");
        return;
    }
    esp_mqtt_client_register_event(client, ESP_EVENT_ANY_ID, on_event, NULL);
    esp_mqtt_client_start(client);
    xTaskCreate(state_task, "mqtt_state", 5120, NULL, 3, NULL);
}
