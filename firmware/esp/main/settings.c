#include "settings.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "device.h"
#include "json_util.h"
#include "maint.h"
#include "nvs.h"

static app_settings cur;
static SemaphoreHandle_t lock;

static void defaults(app_settings *s)
{
    memset(s, 0, sizeof *s);
    snprintf(s->name, sizeof s->name, "P300");
    snprintf(s->tz, sizeof s->tz, "CET-1CEST,M3.5.0,M10.5.0/3");
    snprintf(s->ntp, sizeof s->ntp, "pool.ntp.org");
    snprintf(s->ha_prefix, sizeof s->ha_prefix, "homeassistant");
    s->update_mode = UPDATE_NOTIFY;
    s->update_hour = UPDATE_HOUR_BEFORE_CAL;
    s->zigbee_items = ZB_ITEM_DEFAULT;
    s->zigbee_items16 = (uint16_t)ZB_ITEM_DEFAULT;
}

void settings_init(void)
{
    lock = xSemaphoreCreateMutex();
    defaults(&cur);
    nvs_handle_t h;
    if (nvs_open("cfg", NVS_READONLY, &h) == ESP_OK) {
        app_settings s = cur;
        size_t len = sizeof s;
        /* new fields are only ever appended to the struct: a shorter blob of an older firmware keeps its values and
         * the new fields keep their defaults */
        if (nvs_get_blob(h, "app", &s, &len) == ESP_OK && len >= offsetof(app_settings, wizard_done) && len <= sizeof s) {
            if (len >= offsetof(app_settings, zigbee_items16) + sizeof s.zigbee_items16 &&
                len < offsetof(app_settings, zigbee_items) + sizeof s.zigbee_items)
                s.zigbee_items = s.zigbee_items16; /* blob of a firmware with the 16-bit field */
            cur = s;
        }
        nvs_close(h);
    }
}

const app_settings *settings(void) { return &cur; }

void settings_get(app_settings *out)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    *out = cur;
    xSemaphoreGive(lock);
}

bool settings_set(const app_settings *in)
{
    if (in->update_mode > UPDATE_AUTO || (in->update_hour > 23 && in->update_hour != UPDATE_HOUR_BEFORE_CAL))
        return false;
    app_settings w = *in;
    w.zigbee_items16 = (uint16_t)w.zigbee_items; /* for an older firmware after a rollback */
    nvs_handle_t h;
    if (nvs_open("cfg", NVS_READWRITE, &h) != ESP_OK)
        return false;
    bool ok = nvs_set_blob(h, "app", &w, sizeof w) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    if (ok) {
        xSemaphoreTake(lock, portMAX_DELAY);
        cur = w;
        xSemaphoreGive(lock);
    }
    return ok;
}

size_t settings_json(char *buf, size_t max, bool secrets)
{
    app_settings s;
    settings_get(&s);
    char name[80], tz[120], ntp[150], uri[300], user[150], pass[150], prefix[80], extra[150];
    json_esc(extra, sizeof extra, s.host_extra);
    json_esc(name, sizeof name, s.name);
    json_esc(tz, sizeof tz, s.tz);
    json_esc(ntp, sizeof ntp, s.ntp);
    json_esc(uri, sizeof uri, s.mqtt_uri);
    json_esc(user, sizeof user, s.mqtt_user);
    json_esc(pass, sizeof pass, secrets ? s.mqtt_pass : "");
    json_esc(prefix, sizeof prefix, s.ha_prefix);
    int n = snprintf(buf, max,
                     "\"name\":\"%s\",\"tz\":\"%s\",\"ntp\":\"%s\",\"mqtt_uri\":\"%s\",\"mqtt_user\":\"%s\","
                     "%s%s%s\"mqtt_pass_set\":%s,\"ha_prefix\":\"%s\",\"update_mode\":%u,\"update_hour\":%u,"
                     "\"allow_unsigned\":%s,\"https\":%s,\"wizard_done\":%s,\"host_extra\":\"%s\",\"zigbee\":%s,"
                     "\"zigbee_items\":%u,\"update_frost\":%u,\"antenna\":%u,\"hours_wraps\":%u,\"zigbee_tsrc\":%u",
                     name, tz, ntp, uri, user, secrets ? "\"mqtt_pass\":\"" : "", secrets ? pass : "",
                     secrets ? "\"," : "", s.mqtt_pass[0] ? "true" : "false", prefix, s.update_mode, s.update_hour,
                     s.allow_unsigned ? "true" : "false", s.https ? "true" : "false", s.wizard_done ? "true" : "false",
                     extra, s.zigbee ? "true" : "false", (unsigned)s.zigbee_items, s.update_frost, s.antenna,
                     s.hours_wraps, s.zigbee_tsrc);
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

static bool str(const cJSON *o, const char *key, char *dst, size_t max)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, key);
    if (!v)
        return true;
    if (!cJSON_IsString(v) || strlen(v->valuestring) >= max)
        return false;
    snprintf(dst, max, "%s", v->valuestring);
    return true;
}

static bool num(const cJSON *o, const char *key, uint8_t *dst, int lo, int hi)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, key);
    if (!v)
        return true;
    if (!cJSON_IsNumber(v) || ((v->valueint < lo || v->valueint > hi) && !(hi == 23 && v->valueint == 255)))
        return false;
    *dst = (uint8_t)v->valueint;
    return true;
}

static bool flag(const cJSON *o, const char *key, bool *dst)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, key);
    if (!v)
        return true;
    if (!cJSON_IsBool(v))
        return false;
    *dst = cJSON_IsTrue(v);
    return true;
}

bool settings_from_json(const cJSON *o)
{
    app_settings s;
    settings_get(&s);
    bool ok = str(o, "name", s.name, sizeof s.name) && str(o, "tz", s.tz, sizeof s.tz) &&
              str(o, "ntp", s.ntp, sizeof s.ntp) && str(o, "mqtt_uri", s.mqtt_uri, sizeof s.mqtt_uri) &&
              str(o, "mqtt_user", s.mqtt_user, sizeof s.mqtt_user) &&
              str(o, "mqtt_pass", s.mqtt_pass, sizeof s.mqtt_pass) &&
              str(o, "ha_prefix", s.ha_prefix, sizeof s.ha_prefix) &&
              num(o, "update_mode", &s.update_mode, UPDATE_OFF, UPDATE_AUTO) &&
              num(o, "update_hour", &s.update_hour, 0, 23) && flag(o, "allow_unsigned", &s.allow_unsigned) &&
              flag(o, "https", &s.https) && flag(o, "wizard_done", &s.wizard_done) &&
              str(o, "host_extra", s.host_extra, sizeof s.host_extra) && flag(o, "zigbee", &s.zigbee);
    ok = ok && num(o, "update_frost", &s.update_frost, UPDATE_FROST_POSTPONE, UPDATE_FROST_INSTALL) &&
         num(o, "antenna", &s.antenna, 0, 1) && num(o, "hours_wraps", &s.hours_wraps, 0, 15) &&
         num(o, "zigbee_tsrc", &s.zigbee_tsrc, 0, 0xAA);
    const cJSON *zi = cJSON_GetObjectItemCaseSensitive(o, "zigbee_items");
    if (zi) {
        /* valuedouble: valueint is an int and would not hold bit 31 */
        if (!cJSON_IsNumber(zi) || zi->valuedouble < 0 || zi->valuedouble > (double)ZB_ITEM_ALL ||
            zi->valuedouble != (double)(uint32_t)zi->valuedouble)
            ok = false;
        else
            s.zigbee_items = (uint32_t)zi->valuedouble;
    }
    /* host name characters only: the name goes into the certificate and its name constraints */
    for (const char *p = s.host_extra; *p; p++)
        if (!((*p >= 'a' && *p <= 'z') || (*p >= '0' && *p <= '9') || *p == '-' || *p == '.'))
            ok = false;
    uint8_t wraps = settings()->hours_wraps;
    if (!(ok && s.ha_prefix[0] && settings_set(&s)))
        return false;
    /* gateway mode: the maintenance counters were reset at hours with the old number of overflows */
    if (s.hours_wraps != wraps && !strcmp(device_mode(), "gateway"))
        maint_shift_hours(((int64_t)s.hours_wraps - wraps) * 65536);
    return true;
}
