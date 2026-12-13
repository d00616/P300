/*
 * Web server: UI (web/index.html) and REST API. All /api/ calls except /api/info need a token
 * ("Authorization: Bearer ..."), permissions in auth.h. Bodies are form encoded (a=1&b=2), except JSON for
 * /api/settings and /api/backup. With HTTPS switched on, port 80 only redirects
 * (and still serves the CA certificate, /api/ca.crt).
 */
#include "crumb.h"
#include "esp_core_dump.h"
#include "esp_partition.h"
#include "web.h"

#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "air.h"
#include "mqtt.h"
#include "auth.h"
#include "cJSON.h"
#include "cert.h"
#include "capture.h"
#include "co2log.h"
#include "device.h"
#include "esp_app_desc.h"
#include "esp_http_server.h"
#include "esp_https_server.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "lwip/sockets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ha.h"
#include "json_util.h"
#include "maint.h"
#include "notify.h"
#include "net.h"
#include "p300_regs.h"
#include "selftest.h"
#include "settings.h"
#include "store.h"
#include "tap.h"
#include "sdkconfig.h"
#include "update.h"
#include "zigbee.h"

static const char *TAG = "web";

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[] asm("_binary_index_html_end");

/* ---------------------------------------------------------------- helpers */
static uint8_t scopes_of(httpd_req_t *req)
{
    char h[80];
    if (httpd_req_get_hdr_value_str(req, "Authorization", h, sizeof h) != ESP_OK || strncmp(h, "Bearer ", 7))
        return 0;
    return auth_check(h + 7);
}

static esp_err_t send_json(httpd_req_t *req, const char *json)
{
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t fail(httpd_req_t *req, const char *status, const char *msg)
{
    char b[200], e[160];
    json_esc(e, sizeof e, msg);
    snprintf(b, sizeof b, "{\"error\":\"%s\"}", e);
    httpd_resp_set_status(req, status);
    return send_json(req, b);
}

static bool need(httpd_req_t *req, uint8_t scope)
{
    if (scopes_of(req) & scope)
        return true;
    fail(req, "401 Unauthorized", "token missing or without permission");
    return false;
}

/* whole body, zero terminated; caller frees. NULL if empty, too large or interrupted. */
static char *read_body(httpd_req_t *req, size_t max)
{
    if (!req->content_len || req->content_len > max)
        return NULL;
    char *b = malloc(req->content_len + 1);
    size_t got = 0;
    while (b && got < req->content_len) {
        int r = httpd_req_recv(req, b + got, req->content_len - got);
        if (r <= 0) {
            free(b);
            return NULL;
        }
        got += (size_t)r;
    }
    if (b)
        b[got] = 0;
    return b;
}

/* value of a form field, URL-decoded. false if missing. */
static bool field(const char *body, const char *key, char *out, size_t max)
{
    size_t kl = strlen(key);
    const char *p = body;
    while (p && *p) {
        if (!strncmp(p, key, kl) && p[kl] == '=') {
            p += kl + 1;
            size_t o = 0;
            while (*p && *p != '&' && o + 1 < max) {
                if (*p == '+') {
                    out[o++] = ' ';
                    p++;
                } else if (*p == '%' && isxdigit((unsigned char)p[1]) && isxdigit((unsigned char)p[2])) {
                    char hx[3] = {p[1], p[2], 0};
                    out[o++] = (char)strtol(hx, NULL, 16);
                    p += 3;
                } else {
                    out[o++] = *p++;
                }
            }
            out[o] = 0;
            return true;
        }
        p = strchr(p, '&');
        if (p)
            p++;
    }
    return false;
}

static bool safe_name(const char *s)
{
    for (; *s; s++)
        if (!isalnum((unsigned char)*s) && !strchr(" -_.", *s))
            return false;
    return true;
}

static bool query_flag(httpd_req_t *req, const char *key)
{
    char q[64], v[8];
    return httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK &&
           httpd_query_key_value(q, key, v, sizeof v) == ESP_OK && v[0] == '1';
}

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(800));
    esp_restart();
}

static esp_err_t ok_restart(httpd_req_t *req)
{
    send_json(req, "{\"ok\":true,\"restart\":true}");
    xTaskCreate(restart_task, "restart", 2048, NULL, 1, NULL);
    return ESP_OK;
}

/* ---------------------------------------------------------------- handlers */
static esp_err_t h_index(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-cache"); /* after an update the browser loads the new page */
    return httpd_resp_send(req, index_html_start, index_html_end - index_html_start);
}

static esp_err_t h_info(httpd_req_t *req)
{
    char b[900], name[80];
    json_esc(name, sizeof name, settings()->name);
#ifdef CONFIG_P300_ZIGBEE
    const char *zb = "true";
#else
    const char *zb = "false"; /* this build has no Zigbee: the assistant and the settings hide it */
#endif
    snprintf(b, sizeof b,
             "{\"name\":\"%s\",\"node\":\"%s\",\"host\":\"%s\",\"firmware\":\"%s\",\"mode\":\"%s\",\"setup\":%s,"
             "\"wifi_setup\":%s,\"wizard\":%s,\"https\":%s,\"zigbee\":%s,\"uptime_s\":%lu,\"time_valid\":%s,\"reset\":%d,\"crumb\":\"%08lX\","
             "\"gateway_test\":%s,\"kindle\":%s}",
             name, net_node_id(), net_host(), esp_app_get_description()->version, device_mode(),
             auth_setup_open() ? "true" : "false", net_setup_mode() ? "true" : "false",
             settings()->wizard_done ? "false" : "true", settings()->https ? "true" : "false", zb,
             (unsigned long)(esp_timer_get_time() / 1000000), net_time_valid() ? "true" : "false",
             (int)esp_reset_reason(), (unsigned long)crumb_before(), device_gateway_test() ? "true" : "false",
             P300_KINDLE ? "true" : "false" /* optional kindling aid built in (protocol.h) */);
    size_t n = strlen(b);
    char pj[200];
    size_t pn = crumb_panic_json(pj, sizeof pj);
    if (pn && n + pn + 2 < sizeof b) {
        snprintf(b + n - 1, sizeof b - n + 1, ",%s}", pj);
        n = strlen(b);
    }
    char fw[360];
    if (device_avr_fw_json(fw, sizeof fw) && n + strlen(fw) + 2 < sizeof b)
        snprintf(b + n - 1, sizeof b - n + 1, ",%s}", fw);
    return send_json(req, b);
}

static esp_err_t h_status(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    device_status s;
    device_get_status(&s);
    char b[1400], next[MAINT_NAME];
    ha_extra x = {maint_due(next, sizeof next), next};
    if (!ha_state_json(&s, &x, b, sizeof b))
        return fail(req, "500 Internal Server Error", "status too large");
    /* radio links for the overview (11.12.2026): Wi-Fi RSSI of the access point, Zigbee LQI / RSSI of the parent */
    size_t n = strlen(b);
    wifi_ap_record_t ap;
    int wr = esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0, zl = -1, zr = 0;
    zigbee_link(&zl, &zr);
    if (n > 1 && b[n - 1] == '}')
        snprintf(b + n - 1, sizeof b - n + 1, ",\"wifi_rssi\":%d,\"zb_lqi\":%d,\"zb_rssi\":%d}", wr, zl, zr);
    return send_json(req, b);
}

static esp_err_t h_sensors(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    const size_t SZ = 7168; /* up to 20 sensor-node rows (5 ports x 4 kinds), 3 J8 rows and "air" (air.h) */
    char *b = malloc(SZ);
    if (!b)
        return fail(req, "500 Internal Server Error", "out of memory");
    b[0] = '{';
    size_t n = device_sensors_json(b + 1, SZ - 3);
    size_t a = n ? air_json(b + 1 + n + 7, SZ - n - 10) : 0;
    if (!n || !a) {
        free(b);
        return fail(req, "500 Internal Server Error", "sensors too large");
    }
    memcpy(b + 1 + n, ",\"air\":", 7);
    n += 7 + a;
    b[n + 1] = '}';
    b[n + 2] = 0;
    esp_err_t r = send_json(req, b);
    free(b);
    return r;
}

/* crash dump of the last panic (coredump partition, ELF): GET downloads it (404 without one), POST erase=1 deletes it.
 * Read with: esp-coredump info_corefile -t raw -c dump.elf p300-esp.elf (ELF of the same build; raw: a header comes first) */
static esp_err_t h_coredump_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    size_t addr = 0, size = 0;
    if (esp_core_dump_image_check() != ESP_OK || esp_core_dump_image_get(&addr, &size) != ESP_OK || !size)
        return fail(req, "404 Not Found", "no crash dump");
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, NULL);
    if (!p || addr < p->address || addr + size > p->address + p->size)
        return fail(req, "500 Internal Server Error", "crash dump outside its partition");
    httpd_resp_set_type(req, "application/octet-stream");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"p300-coredump.elf\"");
    char *buf = malloc(1024);
    if (!buf)
        return fail(req, "500 Internal Server Error", "no memory");
    for (size_t o = 0; o < size;) {
        size_t n = size - o < 1024 ? size - o : 1024;
        if (esp_partition_read(p, addr - p->address + o, buf, n) != ESP_OK || httpd_resp_send_chunk(req, buf, (ssize_t)n) != ESP_OK)
            break;
        o += n;
    }
    free(buf);
    return httpd_resp_send_chunk(req, NULL, 0);
}

static esp_err_t h_coredump_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 32), v[4];
    bool erase = body && field(body, "erase", v, sizeof v) && v[0] == '1';
    free(body);
    if (!erase)
        return fail(req, "400 Bad Request", "erase=1 expected");
    return esp_core_dump_image_erase() == ESP_OK ? send_json(req, "{\"ok\":true}")
                                                 : fail(req, "500 Internal Server Error", "erase failed");
}

/* fan test with the housing open (AVR mode): enable=1&exhaust=0..100&supply=0..100, or enable=0 */
static esp_err_t h_fan_test(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 96), v[8];
    if (!body)
        return fail(req, "400 Bad Request", "enable, exhaust, supply expected");
    bool en = field(body, "enable", v, sizeof v) && v[0] == '1';
    long ex = field(body, "exhaust", v, sizeof v) ? strtol(v, NULL, 10) : 0;
    long sup = field(body, "supply", v, sizeof v) ? strtol(v, NULL, 10) : 0;
    free(body);
    if (ex < 0 || ex > 100 || sup < 0 || sup > 100)
        return fail(req, "400 Bad Request", "exhaust and supply 0-100 %");
    const char *err = device_fan_test(en, (uint8_t)ex, (uint8_t)sup);
    return err ? fail(req, "409 Conflict", err) : send_json(req, "{\"ok\":true}");
}

/* installer page (AVR mode): GET all configuration values with default and limits; POST id=<n>&value=<raw>[&force=1] */
static esp_err_t h_params_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    const size_t SZ = 8192; /* 128 values x ~60 characters */
    char *b = malloc(SZ);
    if (!b)
        return fail(req, "500 Internal Server Error", "out of memory");
    b[0] = '{';
    size_t n = device_params_json(b + 1, SZ - 3);
    if (!n) {
        free(b);
        return fail(req, "409 Conflict", "only with the new mainboard (AVR answering)");
    }
    b[n + 1] = '}';
    b[n + 2] = 0;
    esp_err_t r = send_json(req, b);
    free(b);
    return r;
}

static esp_err_t h_params_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 96), v[16];
    if (!body)
        return fail(req, "400 Bad Request", "id, value expected");
    long id = field(body, "id", v, sizeof v) ? strtol(v, NULL, 10) : -1;
    bool have = field(body, "value", v, sizeof v);
    long val = have ? strtol(v, NULL, 10) : 0;
    bool force = field(body, "force", v, sizeof v) && v[0] == '1';
    free(body);
    if (id < 0 || id > 127 || !have)
        return fail(req, "400 Bad Request", "id 0-127 and value expected");
    const char *err = device_param_set((uint8_t)id, (int32_t)val, force);
    return err ? fail(req, "409 Conflict", err) : send_json(req, "{\"ok\":true}");
}

/* gateway test (installer page, user 11.12.2026): enable=1 restarts into the gateway mode against the AVR,
 * enable=0 restarts back (the AVR is reset over UPDI at the start) */
static esp_err_t h_gateway_test(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 32), v[4] = "";
    if (!body)
        return fail(req, "400 Bad Request", "enable=0/1 expected");
    bool have = field(body, "enable", v, sizeof v);
    free(body);
    if (!have || (v[0] != '0' && v[0] != '1'))
        return fail(req, "400 Bad Request", "enable=0/1 expected");
    if (v[0] == '1') {
        if (device_gateway_test())
            return send_json(req, "{\"ok\":true}");
        const char *err = device_gateway_test_start();
        if (err)
            return fail(req, "409 Conflict", err);
    } else if (!device_gateway_test()) {
        return send_json(req, "{\"ok\":true}");
    }
    return ok_restart(req);
}

/* bypass mode (AVR mode): mode=auto|open|closed|open_forced */
static esp_err_t h_bypass(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    static const char *const MODES[] = {"auto", "open", "closed", "open_forced"};
    char *body = read_body(req, 64), v[16] = "";
    if (body)
        field(body, "mode", v, sizeof v);
    free(body);
    int m = -1;
    for (int i = 0; i < 4; i++)
        if (!strcmp(v, MODES[i]))
            m = i;
    if (m < 0)
        return fail(req, "400 Bad Request", "mode=auto, open, closed or open_forced");
    const char *err = device_bypass_mode((uint8_t)m);
    return err ? fail(req, "409 Conflict", err) : send_json(req, "{\"ok\":true}");
}

/* buzzer of the mainboard (AVR mode): count=1..20&on_ms=0..5000&off_ms=0..5000 */
static esp_err_t h_beep(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 96), v[8];
    long n = 1, on = 200, off = 200;
    if (body) {
        if (field(body, "count", v, sizeof v))
            n = strtol(v, NULL, 10);
        if (field(body, "on_ms", v, sizeof v))
            on = strtol(v, NULL, 10);
        if (field(body, "off_ms", v, sizeof v))
            off = strtol(v, NULL, 10);
    }
    free(body);
    if (n < 1 || n > 20 || on < 0 || on > 5000 || off < 0 || off > 5000)
        return fail(req, "400 Bad Request", "count 1-20, on_ms and off_ms 0-5000");
    const char *err = device_beep((uint8_t)n, (uint16_t)on, (uint16_t)off);
    return err ? fail(req, "409 Conflict", err) : send_json(req, "{\"ok\":true}");
}

/* read-only tap of the AVR link (tap.h): mode=ro. Opens TCP port TAP_PORT for the asking address only. */
static esp_err_t h_avr_tap(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    if (strcmp(device_mode(), "avr"))
        return fail(req, "409 Conflict", "only in AVR mode");
    char *body = read_body(req, 64), v[8] = "ro";
    if (body)
        field(body, "mode", v, sizeof v);
    free(body);
    if (strcmp(v, "ro"))
        return fail(req, "400 Bad Request", "mode=ro (read/write is not available)");
    struct sockaddr_storage a;
    socklen_t al = sizeof a;
    uint32_t ip = 0;
    if (getpeername(httpd_req_to_sockfd(req), (struct sockaddr *)&a, &al) == 0) {
        if (a.ss_family == AF_INET)
            ip = ((struct sockaddr_in *)&a)->sin_addr.s_addr;
#if LWIP_IPV6
        else if (a.ss_family == AF_INET6) {
            const uint8_t *b = ((struct sockaddr_in6 *)&a)->sin6_addr.s6_addr;
            static const uint8_t MAPPED[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xFF};
            if (!memcmp(b, MAPPED, 12))
                memcpy(&ip, b + 12, 4);
        }
#endif
    }
    if (!ip)
        return fail(req, "400 Bad Request", "client address is not IPv4");
    char token[33], b[128];
    const char *err = tap_open(ip, token);
    if (err)
        return fail(req, "409 Conflict", err);
    snprintf(b, sizeof b, "{\"port\":%d,\"token\":\"%s\",\"accept_s\":%d,\"mode\":\"ro\"}", TAP_PORT, token,
             TAP_ACCEPT_S);
    esp_err_t r = send_json(req, b);
    memset(token, 0, sizeof token);
    memset(b, 0, sizeof b);
    return r;
}

static esp_err_t h_level(httpd_req_t *req)
{
    if (!need(req, AUTH_CONTROL))
        return ESP_OK;
    char *body = read_body(req, 64), v[8];
    bool ok = body && field(body, "level", v, sizeof v);
    free(body);
    char *end;
    long l = ok ? strtol(v, &end, 10) : -1;
    if (!ok || *end || l < 0 || l > 4)
        return fail(req, "400 Bad Request", "level=0..4 expected (0 off, 1 = 1F, 2-4 = level 1-3)");
    if (!device_set_level((uint8_t)l))
        return fail(req, "503 Service Unavailable", "not accepted by the unit");
    return send_json(req, "{\"ok\":true}");
}

/* same keys as the MQTT commands (ha.c): summer=ON, calibrate=PRESS, bypass_tmax=26, ... */
static esp_err_t h_set(httpd_req_t *req)
{
    char *body = read_body(req, 128), key[24], val[24];
    bool ok = body && field(body, "key", key, sizeof key) && field(body, "value", val, sizeof val);
    free(body);
    if (!ok)
        return fail(req, "400 Bad Request", "key and value expected");
    bool config = !strncmp(key, "bypass_", 7) || !strcmp(key, "demand");
    if (!need(req, config ? AUTH_CONFIG : AUTH_CONTROL))
        return ESP_OK;
    ha_action a;
    if (!ha_command(key, val, strlen(val), &a) || a.kind == HA_ACT_INSTALL_UPDATE)
        return fail(req, "400 Bad Request", "unknown key or bad value");
    bool done = ha_apply(&a);
    return done ? send_json(req, "{\"ok\":true}") : fail(req, "503 Service Unavailable", "not accepted by the unit");
}

static esp_err_t h_settings_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char b[1400];
    size_t n = settings_json(b + 1, sizeof b - 2, false);
    b[0] = '{';
    b[n + 1] = '}';
    b[n + 2] = 0;
    return send_json(req, b);
}

static esp_err_t h_settings_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 2048);
    cJSON *o = body ? cJSON_Parse(body) : NULL;
    free(body);
    bool ok = cJSON_IsObject(o) && settings_from_json(o);
    cJSON_Delete(o);
    if (!ok)
        return fail(req, "400 Bad Request", "JSON object with valid settings expected");
    store_settings_changed();
    return ok_restart(req); /* MQTT, HTTPS, time zone take effect after the restart */
}

static esp_err_t h_backup_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    size_t len;
    char *b = backup_build(query_flag(req, "secrets"), &len);
    if (!b)
        return fail(req, "500 Internal Server Error", "backup failed");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"p300-backup.json\"");
    esp_err_t r = send_json(req, b);
    free(b);
    return r;
}

/* restore: admin, or without login while no token exists (new module: bring everything over in one step) */
static esp_err_t h_backup_post(httpd_req_t *req)
{
    if (!auth_setup_open() && !need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 32768);
    if (!body)
        return fail(req, "400 Bad Request", "backup file expected (max. 32 KB)");
    unsigned flags = (query_flag(req, "skip_cal") ? RESTORE_SKIP_CAL : 0u) | (query_flag(req, "no_cal") ? RESTORE_NO_CAL_START : 0u);
    const char *err = backup_restore(body, strlen(body), flags);
    free(body);
    if (err)
        return fail(req, "400 Bad Request", err);
    return ok_restart(req);
}

static esp_err_t h_backups(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char q[32], v[12];
    if (httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK && httpd_query_key_value(q, "seq", v, sizeof v) == ESP_OK) {
        size_t len;
        char *b = store_read((uint32_t)strtoul(v, NULL, 10), &len);
        if (!b)
            return fail(req, "404 Not Found", "no such version");
        char cd[80];
        snprintf(cd, sizeof cd, "attachment; filename=\"p300-backup-%s.json\"", v);
        httpd_resp_set_hdr(req, "Content-Disposition", cd);
        esp_err_t r = send_json(req, b);
        free(b);
        return r;
    }
    char b[600];
    if (!store_list_json(b, sizeof b))
        return fail(req, "500 Internal Server Error", "list too large");
    return send_json(req, b);
}

static esp_err_t h_setup(httpd_req_t *req)
{
    if (!auth_setup_open())
        return fail(req, "403 Forbidden", "setup already done");
    /* claiming a module (first token) is only possible next to it: in the setup access point, never over the LAN */
    if (!net_setup_mode())
        return fail(req, "403 Forbidden", "only in the setup access point");
    char tok[AUTH_TOKEN_CHARS + 1], b[96];
    if (!auth_create("admin", AUTH_ALL, tok))
        return fail(req, "500 Internal Server Error", "no slot");
    snprintf(b, sizeof b, "{\"token\":\"%s\"}", tok);
    return send_json(req, b);
}

static esp_err_t h_wifi(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN)) /* also in the setup: the admin token is created first, then the network is set */
        return ESP_OK;
    char *body = read_body(req, 300), ssid[40], pass[72], ant[4] = "";
    bool ok = body && field(body, "ssid", ssid, sizeof ssid);
    if (ok && !field(body, "password", pass, sizeof pass))
        pass[0] = 0;
    if (ok && field(body, "antenna", ant, sizeof ant) && (ant[0] == '0' || ant[0] == '1')) {
        app_settings s; /* which antenna: belongs to getting on the air, so it is set together with the network */
        settings_get(&s);
        s.antenna = (uint8_t)(ant[0] - '0');
        settings_set(&s);
    }
    free(body);
    if (!ok || !net_set_wifi(ssid, pass))
        return fail(req, "400 Bad Request", "ssid (and password) expected");
    store_settings_changed();
    return ok_restart(req);
}

static esp_err_t h_tokens_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char b[1024];
    if (!auth_list_json(b, sizeof b))
        return fail(req, "500 Internal Server Error", "list too large");
    return send_json(req, b);
}

static esp_err_t h_tokens_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 128), name[AUTH_NAME], sc[8], del[4], tok[AUTH_TOKEN_CHARS + 1], b[96];
    if (!body)
        return fail(req, "400 Bad Request", "form body expected");
    bool is_del = field(body, "delete", del, sizeof del);
    bool ok = is_del || (field(body, "name", name, sizeof name) && safe_name(name) && field(body, "scopes", sc, sizeof sc));
    free(body);
    if (is_del) {
        if (!auth_delete((uint8_t)atoi(del)))
            return fail(req, "404 Not Found", "no such token");
        store_settings_changed();
        return send_json(req, "{\"ok\":true}");
    }
    if (!ok)
        return fail(req, "400 Bad Request", "name (A-Z a-z 0-9 space - _ .) and scopes (bit mask 1-15) expected");
    int s = atoi(sc);
    if (s < 1 || s > AUTH_ALL)
        return fail(req, "400 Bad Request", "scopes 1-15: 1 read, 2 control, 4 config, 8 admin");
    if (!auth_create(name, (uint8_t)s, tok))
        return fail(req, "409 Conflict", "all token slots used");
    store_settings_changed();
    snprintf(b, sizeof b, "{\"token\":\"%s\"}", tok);
    return send_json(req, b);
}

static esp_err_t h_update_get(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    char b[700];
    size_t n = update_status_json(b, sizeof b - 200);
    if (n > 1) { /* append the self-test state: {...,"selftest":{...}} */
        b[n - 1] = 0;
        char t[200];
        selftest_json(t, sizeof t);
        snprintf(b + n - 1, sizeof b - n + 1, ",\"selftest\":%s}", t);
    }
    return send_json(req, b);
}

static esp_err_t h_update_check(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    update_check_async();
    return send_json(req, "{\"ok\":true}");
}

static esp_err_t h_update_install(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    if (!update_install_async())
        return fail(req, "409 Conflict", "no update key built in: use the upload");
    return send_json(req, "{\"ok\":true}");
}

/* own build or a file in the local network: url=..&sha256=.. (optional), needs "allow unsigned" */
static esp_err_t h_update_url(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 512), url[200], sha[70] = "";
    bool ok = body && field(body, "url", url, sizeof url);
    if (ok)
        field(body, "sha256", sha, sizeof sha);
    free(body);
    if (!ok)
        return fail(req, "400 Bad Request", "url (and optionally sha256) expected");
    const char *err = update_install_url(url, sha);
    return err ? fail(req, "400 Bad Request", err) : send_json(req, "{\"ok\":true,\"restart\":true}");
}

static esp_err_t h_cert(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 16384);
    if (!body)
        return fail(req, "400 Bad Request", "cert and key (PEM, form encoded) or clear=1 expected");
    char *cert = malloc(4096), *key = malloc(4096), flag[4];
    const char *err = NULL;
    if (field(body, "clear", flag, sizeof flag)) {
        cert_clear(); /* back to the self-signed certificate */
    } else if (!cert || !key || !field(body, "cert", cert, 4096) || !field(body, "key", key, 4096)) {
        err = "cert and key expected";
    } else {
        err = cert_set(cert, key);
    }
    free(body);
    free(cert);
    free(key);
    if (err)
        return fail(req, "400 Bad Request", err);
    return ok_restart(req);
}

static esp_err_t h_wifi_scan(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    if (!net_setup_mode())
        return fail(req, "409 Conflict", "only in the setup access point");
    char *b = malloc(1400);
    if (!b || !net_scan_json(b, 1400)) {
        free(b);
        return fail(req, "500 Internal Server Error", "scan failed");
    }
    esp_err_t r = send_json(req, b);
    free(b);
    return r;
}

/* CA certificate for the import into browsers. Public by nature (no login): it only helps to verify this device. */
static esp_err_t h_ca(httpd_req_t *req)
{
    char *ca = cert_ca_pem();
    if (!ca)
        return fail(req, "404 Not Found", "no own CA (an uploaded certificate is in use)");
    char cd[80];
    snprintf(cd, sizeof cd, "attachment; filename=\"%s-ca.crt\"", net_host());
    httpd_resp_set_type(req, "application/x-x509-ca-cert");
    httpd_resp_set_hdr(req, "Content-Disposition", cd);
    esp_err_t r = httpd_resp_sendstr(req, ca);
    free(ca);
    return r;
}

static esp_err_t h_tls_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char b[500];
    if (!cert_info_json(b, sizeof b))
        return fail(req, "500 Internal Server Error", "too large");
    return send_json(req, b);
}

/* JSON: {"https":true|false}, {"host_extra":"p300.fritz.box"} (new CA needed afterwards), {"new_ca":true} */
static esp_err_t h_tls_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 512);
    cJSON *o = body ? cJSON_Parse(body) : NULL;
    free(body);
    if (!cJSON_IsObject(o))
        return fail(req, "400 Bad Request", "JSON object expected");
    const char *err = NULL;
    const cJSON *https = cJSON_GetObjectItemCaseSensitive(o, "https");
    const cJSON *extra = cJSON_GetObjectItemCaseSensitive(o, "host_extra");
    bool restart = false;
    if (cJSON_IsString(extra)) {
        cJSON *s = cJSON_CreateObject();
        cJSON_AddStringToObject(s, "host_extra", extra->valuestring);
        if (!settings_from_json(s))
            err = "host name: only a-z, 0-9, '-' and '.', at most 63 characters";
        cJSON_Delete(s);
    }
    if (!err && cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "new_ca"))) {
        err = cert_new_ca();
        restart = settings()->https;
    }
    if (!err && cJSON_IsBool(https)) {
        char *c = NULL, *k = NULL;
        size_t cl, kl;
        if (cJSON_IsTrue(https) && !cert_get(&c, &cl, &k, &kl)) /* issue the certificate before switching over */
            err = "no certificate could be created";
        free(c);
        free(k);
        if (!err) {
            cJSON *s = cJSON_CreateObject();
            cJSON_AddBoolToObject(s, "https", cJSON_IsTrue(https));
            if (!settings_from_json(s))
                err = "cannot store";
            cJSON_Delete(s);
            restart = true;
        }
    }
    cJSON_Delete(o);
    if (err)
        return fail(req, "400 Bad Request", err);
    store_settings_changed();
    return restart ? ok_restart(req) : send_json(req, "{\"ok\":true}");
}

/* Setup assistant: what the device found (device.h), and whether the assistant was finished */
static esp_err_t h_wizard_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *b = malloc(1600);
    if (!b)
        return fail(req, "500 Internal Server Error", "no memory");
    int o = snprintf(b, 1600, "{\"done\":%s,\"mode\":\"%s\",\"time_valid\":%s,\"backups\":%lu,",
                     settings()->wizard_done ? "true" : "false", device_mode(), net_time_valid() ? "true" : "false",
                     (unsigned long)store_latest());
    size_t n = device_setup_json(b + o, 1600 - (size_t)o - 2);
    if (!n)
        o--; /* nothing known yet: drop the comma */
    b[o + n] = '}';
    b[o + n + 1] = 0;
    esp_err_t r = send_json(req, b);
    free(b);
    return r;
}

/* JSON: {"done":true|false}, or the fields of device_setup_apply() */
static esp_err_t h_wizard_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 1024);
    cJSON *o = body ? cJSON_Parse(body) : NULL;
    free(body);
    if (!cJSON_IsObject(o))
        return fail(req, "400 Bad Request", "JSON object expected");
    const char *err = NULL;
    const cJSON *done = cJSON_GetObjectItemCaseSensitive(o, "done");
    if (cJSON_IsBool(done)) {
        cJSON *s = cJSON_CreateObject();
        cJSON_AddBoolToObject(s, "wizard_done", cJSON_IsTrue(done));
        if (!settings_from_json(s))
            err = "cannot store";
        cJSON_Delete(s);
        store_settings_changed();
    } else {
        err = device_setup_apply(o);
    }
    cJSON_Delete(o);
    return err ? fail(req, "400 Bad Request", err) : send_json(req, "{\"ok\":true}");
}

static esp_err_t h_zigbee_get(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    const size_t SZ = 3200; /* reporting of up to 36 attributes (with the sensor nodes), signals, log */
    char *b = malloc(SZ);
    if (!b)
        return fail(req, "500 Internal Server Error", "out of memory");
    esp_err_t r = zigbee_json(b, SZ) ? send_json(req, b) : fail(req, "500 Internal Server Error", "status too large");
    free(b);
    return r;
}

/* leave=1: forget the Zigbee network and search again (the module restarts); debug=1/0: commands only listed */
static esp_err_t h_zigbee_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 64), dbg[4] = "", lv[4] = "", an[4] = "";
    bool has_dbg = body && field(body, "debug", dbg, sizeof dbg);
    bool leave = body && field(body, "leave", lv, sizeof lv) && !strcmp(lv, "1");
    bool announce = body && field(body, "announce", an, sizeof an) && !strcmp(an, "1");
    free(body);
    if (has_dbg)
        return zigbee_debug(!strcmp(dbg, "1")) ? send_json(req, "{\"ok\":true}") : fail(req, "409 Conflict", "Zigbee is not running");
    if (announce)
        return zigbee_announce() ? send_json(req, "{\"ok\":true}") : fail(req, "409 Conflict", "Zigbee is not in a network");
    if (!leave) /* before 06.12.2026 any other POST left the network */
        return fail(req, "400 Bad Request", "leave=1, announce=1 or debug=0/1");
    return zigbee_leave() ? send_json(req, "{\"ok\":true,\"restart\":true}") : fail(req, "409 Conflict", "Zigbee is not running");
}

static esp_err_t h_maint_get(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    size_t max = 4096;
    char *b = malloc(max);
    if (!b)
        return fail(req, "500 Internal Server Error", "no memory");
    int o = snprintf(b, max, "{\"asked\":%s,\"items\":", maint_asked() ? "true" : "false");
    size_t n = maint_json(b + o, max - (size_t)o - 2);
    if (!n) {
        free(b);
        return fail(req, "500 Internal Server Error", "list too large");
    }
    b[o + n] = '}';
    b[o + n + 1] = 0;
    esp_err_t r = send_json(req, b);
    free(b);
    return r;
}

/* JSON: {"asked":true,"enable_all":true} (setup question), or maint_update() fields */
static esp_err_t h_maint_post(httpd_req_t *req)
{
    if (!need(req, AUTH_CONFIG))
        return ESP_OK;
    char *body = read_body(req, 2048);
    cJSON *o = body ? cJSON_Parse(body) : NULL;
    free(body);
    if (!cJSON_IsObject(o))
        return fail(req, "400 Bad Request", "JSON object expected");
    const char *err = NULL;
    if (cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "asked")))
        maint_set_asked(cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "enable_all")));
    else
        err = maint_update(o);
    cJSON_Delete(o);
    return err ? fail(req, "400 Bad Request", err) : send_json(req, "{\"ok\":true}");
}

static esp_err_t h_maint_reset(httpd_req_t *req)
{
    if (!need(req, AUTH_CONTROL))
        return ESP_OK;
    char *body = read_body(req, 64), id[20];
    bool ok = body && field(body, "id", id, sizeof id);
    free(body);
    if (!ok || !maint_reset(id))
        return fail(req, "400 Bad Request", "id unknown or operating hours not known yet");
    return send_json(req, "{\"ok\":true}");
}

static esp_err_t h_notify_get(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char b[2000];
    if (!notify_json(b, sizeof b, false))
        return fail(req, "500 Internal Server Error", "too large");
    return send_json(req, b);
}

static esp_err_t h_notify_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 2048);
    cJSON *o = body ? cJSON_Parse(body) : NULL;
    free(body);
    const char *err = cJSON_IsObject(o) ? notify_set(o) : "JSON object expected";
    cJSON_Delete(o);
    return err ? fail(req, "400 Bad Request", err) : send_json(req, "{\"ok\":true}");
}

static esp_err_t h_notify_test(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    const char *err = notify_test();
    return err ? fail(req, "502 Bad Gateway", err) : send_json(req, "{\"ok\":true}");
}

static esp_err_t h_restart(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    return ok_restart(req);
}

static esp_err_t h_redirect(httpd_req_t *req)
{
    char host[64], loc[64 + CONFIG_HTTPD_MAX_URI_LEN + 16];
    if (httpd_req_get_hdr_value_str(req, "Host", host, sizeof host) != ESP_OK)
        snprintf(host, sizeof host, "%s.local", net_node_id());
    char *colon = strchr(host, ':');
    if (colon)
        *colon = 0;
    snprintf(loc, sizeof loc, "https://%s%s", host, req->uri);
    httpd_resp_set_status(req, "301 Moved Permanently");
    httpd_resp_set_hdr(req, "Location", loc);
    return httpd_resp_send(req, NULL, 0);
}

/* ---------------------------------------------------------------- CO2 history and maintenance calibration */
static bool chunk_out(void *ctx, const char *s, size_t n)
{
    return httpd_resp_send_chunk((httpd_req_t *)ctx, s, (ssize_t)n) == ESP_OK;
}

static esp_err_t h_co2_get(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    httpd_resp_set_type(req, "application/json");
    co2log_json(chunk_out, req);
    return httpd_resp_send_chunk(req, NULL, 0);
}

/* frc=<ppm> (0 = outdoor level of the settings) [&port=0-4: SCD41 on J30-J34, default the control sensor], abort=1, reset=1; disable=<CTRL_F_* mask> (automatic functions off
 * at runtime, 0 = all on again); flow=<m3/h>&minutes=<n> (minimum exhaust flow, e.g. room sensors; flow=0 clears) */
static esp_err_t h_co2_post(httpd_req_t *req)
{
    char *body = read_body(req, 64), v[8];
    if (!body)
        return fail(req, "400 Bad Request", "frc=<ppm>, abort=1, reset=1, disable=<mask> or flow=<m3/h> expected");
    bool ok, known = true;
    if (field(body, "frc", v, sizeof v)) {
        long ref = strtol(v, NULL, 10);
        long port = field(body, "port", v, sizeof v) ? strtol(v, NULL, 10) : -1; /* -1: the control sensor */
        free(body);
        if (!need(req, AUTH_CONTROL))
            return ESP_OK;
        ok = ref >= 0 && ref <= 2000 && port >= -1 && port < 5 /* NODE_PORTS */ &&
             device_co2_frc_port(port < 0 ? 0xFF : (uint8_t)port, (uint16_t)ref);
    } else if (field(body, "abort", v, sizeof v)) {
        free(body);
        if (!need(req, AUTH_CONTROL))
            return ESP_OK;
        ok = device_co2_abort();
    } else if (field(body, "disable", v, sizeof v)) {
        free(body);
        if (!need(req, AUTH_CONTROL))
            return ESP_OK;
        long m = strtol(v, NULL, 10);
        ok = m >= 0 && m <= CTRL_F_ALL && device_ctrl_disable((uint8_t)m);
    } else if (field(body, "flow", v, sizeof v)) {
        char mins[8] = "0";
        field(body, "minutes", mins, sizeof mins);
        free(body);
        if (!need(req, AUTH_CONTROL))
            return ESP_OK;
        long f = strtol(v, NULL, 10), mi = strtol(mins, NULL, 10);
        ok = f >= 0 && f <= 400 && mi >= 0 && mi <= 65535 && device_request_flow((uint16_t)f, (uint16_t)mi);
    } else if (field(body, "reset", v, sizeof v)) {
        free(body);
        if (!need(req, AUTH_CONFIG))
            return ESP_OK;
        ok = device_co2_reset();
    } else {
        free(body);
        known = ok = false;
    }
    if (!known)
        return fail(req, "400 Bad Request", "frc=<ppm>, abort=1, reset=1, disable=<mask> or flow=<m3/h> expected");
    return ok ? send_json(req, "{\"ok\":true}") : fail(req, "503 Service Unavailable", "not accepted (no CO2 sensor?)");
}

/* capture of the internal variables of the original (gateway mode) */
static esp_err_t capture_status(httpd_req_t *req)
{
    char b[400];
    capture_status_json(b, sizeof b);
    return send_json(req, b);
}

/* timer programs (Reg 512-631, 6 registers each: level, days, start h/m, end h/m; modbus.md "Timer programs"); the
 * mainboard (original or AVR) stores and runs them itself, also across midnight (end checked on its own day) */
static esp_err_t h_programs_get(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    char b[1800];
    size_t o = (size_t)snprintf(b, sizeof b, "{\"clock\":[%d,%d,%d],\"programs\":[", device_read_reg(P300_REG_WEEKDAY),
                                device_read_reg(P300_REG_HOUR), device_read_reg(P300_REG_MINUTE));
    for (unsigned i = 0; i < P300_PROGRAMS; i++) {
        int v[P300_PROG_SIZE];
        for (unsigned k = 0; k < P300_PROG_SIZE; k++)
            v[k] = device_read_reg((uint16_t)(P300_PROG_BASE + i * P300_PROG_SIZE + k));
        if (v[0] < 0)
            return fail(req, "503 Service Unavailable", "programs not read yet");
        o += (size_t)snprintf(b + o, sizeof b - o, "%s[%d,%d,%d,%d,%d,%d]", i ? "," : "", v[0], v[1], v[2], v[3], v[4],
                              v[5]);
    }
    device_status st;
    int run = device_get_status(&st) ? st.program : -1; /* running program, highlighted on the page */
    snprintf(b + o, sizeof b - o, "],\"running\":%d}", run);
    return send_json(req, b);
}

static bool hhmm(const char *s, uint8_t *h, uint8_t *m)
{
    unsigned a, c;
    if (sscanf(s, "%u:%u", &a, &c) != 2 || a > 23 || c > 59)
        return false;
    *h = (uint8_t)a;
    *m = (uint8_t)c;
    return true;
}

/* form: n=0..19 and delete=1, or level=1..3, days=1..127 (Monday = 1 ... Sunday = 64), start=HH:MM, end=HH:MM */
static esp_err_t h_programs_post(httpd_req_t *req)
{
    if (!need(req, AUTH_CONTROL))
        return ESP_OK;
    char *body = read_body(req, 256), n[8] = "", lv[8] = "", dy[8] = "", st[8] = "", en[8] = "", del[4] = "";
    if (body) {
        field(body, "n", n, sizeof n);
        field(body, "level", lv, sizeof lv);
        field(body, "days", dy, sizeof dy);
        field(body, "start", st, sizeof st);
        field(body, "end", en, sizeof en);
        field(body, "delete", del, sizeof del);
    }
    free(body);
    int idx = atoi(n), level = atoi(lv), days = atoi(dy);
    uint8_t v[P300_PROG_SIZE] = {0};
    if (!n[0] || idx < 0 || idx >= P300_PROGRAMS)
        return fail(req, "400 Bad Request", "n: program 0-19");
    if (strcmp(del, "1")) {
        if (level < 1 || level > 3 || days < 1 || days > 127 || !hhmm(st, &v[P300_PROG_START_H], &v[P300_PROG_START_M]) ||
            !hhmm(en, &v[P300_PROG_END_H], &v[P300_PROG_END_M]))
            return fail(req, "400 Bad Request", "level 1-3, days 1-127, start and end HH:MM expected");
        if (v[2] == v[4] && v[3] == v[5])
            return fail(req, "400 Bad Request", "start and end are equal");
        v[P300_PROG_LEVEL] = (uint8_t)level;
        v[P300_PROG_DAYS] = (uint8_t)days;
    }
    /* one write of the six registers (the remote control deletes a program the same way) */
    if (!device_write_regs((uint16_t)(P300_PROG_BASE + idx * P300_PROG_SIZE), v, P300_PROG_SIZE))
        return fail(req, "503 Service Unavailable", "not accepted by the unit");
    return send_json(req, "{\"ok\":true}");
}

static esp_err_t h_capture_get(httpd_req_t *req)
{
    return need(req, AUTH_READ) ? capture_status(req) : ESP_OK;
}

static esp_err_t h_capture_log(httpd_req_t *req)
{
    if (!need(req, AUTH_READ))
        return ESP_OK;
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"p300-capture.txt\"");
    if (!capture_text(chunk_out, req))
        httpd_resp_send_chunk(req, "# no capture\n", HTTPD_RESP_USE_STRLEN);
    return httpd_resp_send_chunk(req, NULL, 0);
}

/* start=1 [mask=0x347] [interval=<s>] [minutes=<n>] [calibration=1], stop=1, clear=1 */
static esp_err_t h_capture_post(httpd_req_t *req)
{
    if (!need(req, AUTH_ADMIN))
        return ESP_OK;
    char *body = read_body(req, 128), v[12];
    if (!body)
        return fail(req, "400 Bad Request", "start=1, stop=1 or clear=1 expected");
    const char *err = NULL;
    if (field(body, "start", v, sizeof v)) {
        unsigned long mask = 0, iv = 1, mins = 0;
        if (field(body, "mask", v, sizeof v))
            mask = strtoul(v, NULL, 0);
        if (field(body, "interval", v, sizeof v))
            iv = strtoul(v, NULL, 10);
        if (field(body, "minutes", v, sizeof v))
            mins = strtoul(v, NULL, 10);
        bool cal = field(body, "calibration", v, sizeof v) && v[0] == '1';
        err = mask > 0xFFFF || iv > 3600 || mins > 65535 ? "values out of range"
                                                         : capture_start((uint16_t)mask, (uint16_t)iv, (uint16_t)mins, cal);
    } else if (field(body, "stop", v, sizeof v)) {
        capture_stop();
    } else if (field(body, "clear", v, sizeof v)) {
        capture_clear();
    } else {
        err = "start=1, stop=1 or clear=1 expected";
    }
    free(body);
    return err ? fail(req, "400 Bad Request", err) : capture_status(req);
}

/* ---------------------------------------------------------------- start */
static const httpd_uri_t URIS[] = {
    {"/", HTTP_GET, h_index, NULL},
    {"/api/info", HTTP_GET, h_info, NULL},
    {"/api/coredump", HTTP_GET, h_coredump_get, NULL},
    {"/api/coredump", HTTP_POST, h_coredump_post, NULL},
    {"/api/status", HTTP_GET, h_status, NULL},
    {"/api/sensors", HTTP_GET, h_sensors, NULL},
    {"/api/fan_test", HTTP_POST, h_fan_test, NULL},
    {"/api/params", HTTP_GET, h_params_get, NULL},
    {"/api/params", HTTP_POST, h_params_post, NULL},
    {"/api/gateway_test", HTTP_POST, h_gateway_test, NULL},
    {"/api/avr/tap", HTTP_POST, h_avr_tap, NULL},
    {"/api/bypass", HTTP_POST, h_bypass, NULL},
    {"/api/beep", HTTP_POST, h_beep, NULL},
    {"/api/level", HTTP_POST, h_level, NULL},
    {"/api/set", HTTP_POST, h_set, NULL},
    {"/api/settings", HTTP_GET, h_settings_get, NULL},
    {"/api/settings", HTTP_POST, h_settings_post, NULL},
    {"/api/backup", HTTP_GET, h_backup_get, NULL},
    {"/api/backup", HTTP_POST, h_backup_post, NULL},
    {"/api/backups", HTTP_GET, h_backups, NULL},
    {"/api/setup", HTTP_POST, h_setup, NULL},
    {"/api/wifi", HTTP_POST, h_wifi, NULL},
    {"/api/wifi/scan", HTTP_GET, h_wifi_scan, NULL},
    {"/api/ca.crt", HTTP_GET, h_ca, NULL},
    {"/api/tls", HTTP_GET, h_tls_get, NULL},
    {"/api/tls", HTTP_POST, h_tls_post, NULL},
    {"/api/zigbee", HTTP_GET, h_zigbee_get, NULL},
    {"/api/zigbee", HTTP_POST, h_zigbee_post, NULL},
    {"/api/wizard", HTTP_GET, h_wizard_get, NULL},
    {"/api/wizard", HTTP_POST, h_wizard_post, NULL},
    {"/api/tokens", HTTP_GET, h_tokens_get, NULL},
    {"/api/tokens", HTTP_POST, h_tokens_post, NULL},
    {"/api/update", HTTP_GET, h_update_get, NULL},
    {"/api/update/check", HTTP_POST, h_update_check, NULL},
    {"/api/update/install", HTTP_POST, h_update_install, NULL},
    {"/api/update/url", HTTP_POST, h_update_url, NULL},
    {"/api/cert", HTTP_POST, h_cert, NULL},
    {"/api/restart", HTTP_POST, h_restart, NULL},
    {"/api/maintenance", HTTP_GET, h_maint_get, NULL},
    {"/api/maintenance", HTTP_POST, h_maint_post, NULL},
    {"/api/maintenance/reset", HTTP_POST, h_maint_reset, NULL},
    {"/api/notify", HTTP_GET, h_notify_get, NULL},
    {"/api/notify", HTTP_POST, h_notify_post, NULL},
    {"/api/notify/test", HTTP_POST, h_notify_test, NULL},
    {"/api/co2", HTTP_GET, h_co2_get, NULL},
    {"/api/co2", HTTP_POST, h_co2_post, NULL},
    {"/api/programs", HTTP_GET, h_programs_get, NULL},
    {"/api/programs", HTTP_POST, h_programs_post, NULL},
    {"/api/capture", HTTP_GET, h_capture_get, NULL},
    {"/api/capture", HTTP_POST, h_capture_post, NULL},
    {"/api/capture/log", HTTP_GET, h_capture_log, NULL},
};
#define N_URIS (sizeof URIS / sizeof URIS[0])

static void register_all(httpd_handle_t srv)
{
    for (size_t i = 0; i < N_URIS; i++)
        httpd_register_uri_handler(srv, &URIS[i]);
}

/* Renewal of the server certificate of the own CA (cert.h). The new one is taken into use with a restart of the
 * module, at night; the ventilation is not affected (the AVR or the original mainboard controls it). If fewer than
 * 7 days are left, it does not wait for the night. */
static void renew_task(void *arg)
{
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(3600000));
        if (!settings()->https || !cert_renew_due() || device_busy())
            continue;
        time_t now = time(NULL);
        struct tm lt;
        localtime_r(&now, &lt);
        char info[300], *p;
        long long exp = 0;
        if (cert_info_json(info, sizeof info) && (p = strstr(info, "\"not_after\":")))
            exp = atoll(p + 12);
        bool urgent = exp == 0 || (long long)now > exp - 7 * 86400;
        if (lt.tm_hour != 3 && !urgent)
            continue;
        const char *err = cert_issue();
        if (err) {
            ESP_LOGE(TAG, "certificate renewal failed: %s", err);
            continue;
        }
        ESP_LOGW(TAG, "server certificate renewed: restart");
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }
}

void web_start(void)
{
    httpd_handle_t srv = NULL;
    xTaskCreate(renew_task, "renew", 4096, NULL, 1, NULL);
    if (settings()->https && !net_setup_mode()) {
        char *cert, *key;
        size_t cl, kl;
        if (cert_get(&cert, &cl, &key, &kl)) {
            httpd_ssl_config_t c = HTTPD_SSL_CONFIG_DEFAULT();
            c.httpd.max_uri_handlers = N_URIS + 2;
            c.httpd.stack_size = 10240;
            c.httpd.max_open_sockets = 3; /* each TLS session needs about 40 KB */
            c.servercert = (const uint8_t *)cert;
            c.servercert_len = cl;
            c.prvtkey_pem = (const uint8_t *)key;
            c.prvtkey_len = kl;
            if (httpd_ssl_start(&srv, &c) == ESP_OK) { /* the server keeps the pointers: cert/key stay allocated */
                register_all(srv);
                httpd_config_t r = HTTPD_DEFAULT_CONFIG();
                r.ctrl_port = ESP_HTTPD_DEF_CTRL_PORT + 2; /* +1 is taken by the HTTPS server (HTTPD_SSL_CONFIG_DEFAULT) */
                r.max_uri_handlers = 3;
                r.uri_match_fn = httpd_uri_match_wildcard;
                httpd_handle_t red;
                const httpd_uri_t any = {"/*", HTTP_GET, h_redirect, NULL};
                const httpd_uri_t ca = {"/api/ca.crt", HTTP_GET, h_ca, NULL}; /* registered first: wins over the wildcard */
                if (httpd_start(&red, &r) == ESP_OK) {
                    httpd_register_uri_handler(red, &ca);
                    httpd_register_uri_handler(red, &any);
                }
                ESP_LOGI(TAG, "HTTPS on port 443, port 80 redirects");
                return;
            }
            free(cert);
            free(key);
        }
        ESP_LOGE(TAG, "HTTPS not possible, falling back to HTTP");
    }
    httpd_config_t c = HTTPD_DEFAULT_CONFIG();
    c.max_uri_handlers = N_URIS + 2;
    c.stack_size = 10240;
    if (httpd_start(&srv, &c) != ESP_OK) {
        ESP_LOGE(TAG, "web server not started");
        return;
    }
    register_all(srv);
}
