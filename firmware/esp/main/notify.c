/*
 * Notifications by e-mail (SMTP over TLS, port 465), configured in the web UI. Events:
 *   - a fault of the unit appears (not warnings), the unit stops answering for 10 min / answers again,
 *   - a maintenance counter becomes due,
 *   - a firmware update was rolled back or the AVR could not be flashed: the mail carries a prefilled GitHub issue
 *     link (version, mode, reason; no personal data); the user opens the issue with his own account and can add data
 *     there. No token on the device.
 * Each kind of event sends at most one mail per 10 minutes.
 */
#include "notify.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "cJSON.h"
#include "device.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_tls.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "json_util.h"
#include "maint.h"
#include "net.h"
#include "notify_fmt.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "selftest.h"
#include "settings.h"
#include "store.h"

static const char *TAG = "notify";

typedef struct {
    uint8_t enabled;
    uint8_t on_fault, on_offline, on_maint, on_update;
    uint8_t on_report;      /* regular status mail: filters / maintenance counters, calibration */
    uint16_t report_days;   /* its interval */
    uint16_t port;
    char host[64], user[64], pass[64], from[64], to[128];
} notify_cfg;

static notify_cfg cfg;
/* webhook (11.12.2026, user): a second channel for the same events; own NVS key so the mail settings stay valid */
enum { HOOK_NTFY = 0, HOOK_JSON = 1 };
typedef struct {
    uint8_t on, format;
    char url[192], token[96]; /* token: "Authorization: Bearer" (ntfy access token), empty = none */
} hook_cfg;
static hook_cfg hook;
static SemaphoreHandle_t lock;
static char last_error[96] = "";

/* ---------------------------------------------------------------- settings */
static void save(void)
{
    nvs_handle_t h;
    if (nvs_open("notify", NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_blob(h, "cfg", &cfg, sizeof cfg);
    nvs_set_blob(h, "hook", &hook, sizeof hook);
    nvs_commit(h);
    nvs_close(h);
    store_settings_changed();
}

void notify_init(void)
{
    lock = xSemaphoreCreateMutex();
    memset(&cfg, 0, sizeof cfg);
    cfg.port = 465;
    cfg.on_fault = cfg.on_offline = cfg.on_maint = cfg.on_update = 1;
    cfg.report_days = 30;
    nvs_handle_t h;
    if (nvs_open("notify", NVS_READONLY, &h) == ESP_OK) {
        notify_cfg c;
        size_t len = sizeof c;
        if (nvs_get_blob(h, "cfg", &c, &len) == ESP_OK && len == sizeof c)
            cfg = c;
        hook_cfg k;
        len = sizeof k;
        if (nvs_get_blob(h, "hook", &k, &len) == ESP_OK && len == sizeof k)
            hook = k;
        nvs_close(h);
    }
}

size_t notify_json(char *buf, size_t max, bool secrets)
{
    char host[140], user[140], pass[140], from[140], to[270], err[200], url[400], tok[200];
    xSemaphoreTake(lock, portMAX_DELAY);
    json_esc(host, sizeof host, cfg.host);
    json_esc(user, sizeof user, cfg.user);
    json_esc(pass, sizeof pass, secrets ? cfg.pass : "");
    json_esc(from, sizeof from, cfg.from);
    json_esc(to, sizeof to, cfg.to);
    json_esc(err, sizeof err, last_error);
    json_esc(url, sizeof url, hook.url);
    json_esc(tok, sizeof tok, secrets ? hook.token : "");
    int n = snprintf(buf, max,
                     "{\"enabled\":%s,\"host\":\"%s\",\"port\":%u,\"user\":\"%s\",%s%s%s\"pass_set\":%s,\"from\":\"%s\","
                     "\"to\":\"%s\",\"on_fault\":%s,\"on_offline\":%s,\"on_maint\":%s,\"on_update\":%s,"
                     "\"on_report\":%s,\"report_days\":%u,\"last_error\":\"%s\",\"hook_on\":%s,\"hook_url\":\"%s\","
                     "\"hook_format\":\"%s\",%s%s%s\"hook_token_set\":%s}",
                     cfg.enabled ? "true" : "false", host, cfg.port, user, secrets ? "\"pass\":\"" : "",
                     secrets ? pass : "", secrets ? "\"," : "", cfg.pass[0] ? "true" : "false", from, to,
                     cfg.on_fault ? "true" : "false", cfg.on_offline ? "true" : "false",
                     cfg.on_maint ? "true" : "false", cfg.on_update ? "true" : "false",
                     cfg.on_report ? "true" : "false", cfg.report_days, err, hook.on ? "true" : "false", url,
                     hook.format == HOOK_JSON ? "json" : "ntfy", secrets ? "\"hook_token\":\"" : "", secrets ? tok : "",
                     secrets ? "\"," : "", hook.token[0] ? "true" : "false");
    xSemaphoreGive(lock);
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

static bool str(const cJSON *o, const char *k, char *dst, size_t max)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, k);
    if (!v)
        return true;
    if (!cJSON_IsString(v) || strlen(v->valuestring) >= max || strpbrk(v->valuestring, "\r\n"))
        return false; /* no line breaks: they would inject SMTP commands or headers */
    snprintf(dst, max, "%s", v->valuestring);
    return true;
}

static void flag(const cJSON *o, const char *k, uint8_t *dst)
{
    const cJSON *v = cJSON_GetObjectItemCaseSensitive(o, k);
    if (cJSON_IsBool(v))
        *dst = cJSON_IsTrue(v);
}

const char *notify_set(const cJSON *o)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    notify_cfg c = cfg;
    hook_cfg k = hook;
    bool hk = str(o, "hook_url", k.url, sizeof k.url) && str(o, "hook_token", k.token, sizeof k.token);
    flag(o, "hook_on", &k.on);
    const cJSON *hf = cJSON_GetObjectItemCaseSensitive(o, "hook_format");
    if (cJSON_IsString(hf))
        k.format = !strcmp(hf->valuestring, "json") ? HOOK_JSON : HOOK_NTFY;
    if (k.url[0] && strncmp(k.url, "https://", 8) && strncmp(k.url, "http://", 7))
        hk = false;
    if (k.on && !k.url[0])
        hk = false;
    bool ok = str(o, "host", c.host, sizeof c.host) && str(o, "user", c.user, sizeof c.user) &&
              str(o, "pass", c.pass, sizeof c.pass) && str(o, "from", c.from, sizeof c.from) &&
              str(o, "to", c.to, sizeof c.to);
    const cJSON *p = cJSON_GetObjectItemCaseSensitive(o, "port");
    if (cJSON_IsNumber(p)) {
        if (p->valueint < 1 || p->valueint > 65535)
            ok = false;
        else
            c.port = (uint16_t)p->valueint;
    }
    flag(o, "enabled", &c.enabled);
    flag(o, "on_fault", &c.on_fault);
    flag(o, "on_offline", &c.on_offline);
    flag(o, "on_maint", &c.on_maint);
    flag(o, "on_update", &c.on_update);
    flag(o, "on_report", &c.on_report);
    const cJSON *rd = cJSON_GetObjectItemCaseSensitive(o, "report_days");
    if (cJSON_IsNumber(rd)) {
        if (rd->valueint < 1 || rd->valueint > 365)
            ok = false;
        else
            c.report_days = (uint16_t)rd->valueint;
    }
    if (ok && c.enabled && (!c.host[0] || !c.from[0] || !c.to[0]))
        ok = false;
    if (ok && hk) {
        cfg = c;
        hook = k;
    }
    xSemaphoreGive(lock);
    if (!hk)
        return "Webhook: eine Adresse mit http:// oder https:// ist nötig (ohne Zeilenumbrüche)";
    if (!ok)
        return "ungültige Werte (Server, Absender und Empfänger sind nötig; ohne Zeilenumbrüche)";
    save();
    return NULL;
}

/* ---------------------------------------------------------------- SMTP over TLS */
/* reads the reply; returns the code of its last line ("NNN text", earlier lines are "NNN-text"), -1 on error */
static int smtp_reply(esp_tls_t *t, char *line, size_t max)
{
    size_t o = 0;
    for (;;) {
        char c;
        if (esp_tls_conn_read(t, &c, 1) <= 0)
            return -1;
        if (c == '\n') {
            line[o] = 0;
            if (o >= 4 && line[3] == ' ')
                return atoi(line);
            o = 0;
            continue;
        }
        if (o + 1 < max)
            line[o++] = c;
    }
}

static bool smtp_cmd(esp_tls_t *t, const char *cmd, int expect, char *buf, size_t max)
{
    if (cmd && esp_tls_conn_write(t, cmd, strlen(cmd)) < 0)
        return false;
    int code = smtp_reply(t, buf, max);
    if (code != expect) {
        snprintf(last_error, sizeof last_error, "SMTP %d nach %.20s", code, cmd ? cmd : "Verbindungsaufbau");
        return false;
    }
    return true;
}

static void rfc2822_date(char *out, size_t max)
{
    time_t now = time(NULL);
    struct tm lt;
    localtime_r(&now, &lt);
    strftime(out, max, "%a, %d %b %Y %H:%M:%S %z", &lt);
}

/* the events stay English keys (webhook JSON "event", urgency); subject of the mail and title of the webhook are German */
static const char *title_of(const char *event)
{
    static const char *const T[][2] = {{"fault", "Störung"},
                                       {"unit does not answer", "Gerät antwortet nicht"},
                                       {"unit answers again", "Gerät antwortet wieder"},
                                       {"firmware problem", "Firmware-Problem"},
                                       {"maintenance due", "Wartung fällig"},
                                       {"status", "Status"},
                                       {"test", "Test"}};
    for (size_t i = 0; i < sizeof T / sizeof T[0]; i++)
        if (!strcmp(event, T[i][0]))
            return T[i][1];
    return event;
}

static bool send_mail(const char *subject, const char *body)
{
    notify_cfg c;
    xSemaphoreTake(lock, portMAX_DELAY);
    c = cfg;
    xSemaphoreGive(lock);
    if (!c.enabled || !net_connected())
        return false;
    esp_tls_cfg_t tc = {.crt_bundle_attach = esp_crt_bundle_attach, .timeout_ms = 15000};
    esp_tls_t *t = esp_tls_init();
    if (!t)
        return false;
    bool ok = false;
    char *buf = malloc(512), *msg = malloc(4096);
    if (!buf || !msg)
        goto out;
    if (esp_tls_conn_new_sync(c.host, (int)strlen(c.host), c.port, &tc, t) != 1) {
        snprintf(last_error, sizeof last_error, "keine TLS-Verbindung zu %s:%u", c.host, c.port);
        goto out;
    }
    if (!smtp_cmd(t, NULL, 220, buf, 512) || !smtp_cmd(t, "EHLO p300\r\n", 250, buf, 512))
        goto out;
    if (c.user[0]) {
        uint8_t plain[140];
        size_t ul = strlen(c.user), pl = strlen(c.pass);
        plain[0] = 0;
        memcpy(plain + 1, c.user, ul);
        plain[1 + ul] = 0;
        memcpy(plain + 2 + ul, c.pass, pl);
        char b64[200], cmd[220];
        base64_encode(b64, sizeof b64, plain, 2 + ul + pl);
        snprintf(cmd, sizeof cmd, "AUTH PLAIN %s\r\n", b64);
        if (!smtp_cmd(t, cmd, 235, buf, 512))
            goto out;
    }
    snprintf(msg, 4096, "MAIL FROM:<%s>\r\n", c.from);
    if (!smtp_cmd(t, msg, 250, buf, 512))
        goto out;
    char to[sizeof c.to];
    snprintf(to, sizeof to, "%s", c.to);
    for (char *save = NULL, *r = strtok_r(to, ", ;", &save); r; r = strtok_r(NULL, ", ;", &save)) {
        snprintf(msg, 4096, "RCPT TO:<%s>\r\n", r);
        if (!smtp_cmd(t, msg, 250, buf, 512))
            goto out;
    }
    if (!smtp_cmd(t, "DATA\r\n", 354, buf, 512))
        goto out;
    char date[48], subj[160];
    rfc2822_date(date, sizeof date);
    snprintf(subj, sizeof subj, "%s: %s", settings()->name, title_of(subject));
    size_t n = mail_message(msg, 4096 - 6, c.from, c.to, subj, net_time_valid() ? date : NULL, body);
    if (!n) {
        snprintf(last_error, sizeof last_error, "Nachricht zu lang");
        goto out;
    }
    memcpy(msg + n, ".\r\n", 4);
    ok = smtp_cmd(t, msg, 250, buf, 512);
    smtp_cmd(t, "QUIT\r\n", 221, buf, 512);
    if (ok)
        last_error[0] = 0;
out:
    esp_tls_conn_destroy(t);
    free(buf);
    free(msg);
    ESP_LOGI(TAG, "mail \"%s\": %s", subject, ok ? "sent" : last_error);
    return ok;
}

/* ---------------------------------------------------------------- events */
/* ---------------------------------------------------------------- webhook (ntfy or JSON) */
static bool send_hook(const char *subject, const char *body)
{
    hook_cfg k;
    xSemaphoreTake(lock, portMAX_DELAY);
    k = hook;
    xSemaphoreGive(lock);
    if (!k.on || !k.url[0] || !net_connected())
        return false;
    bool urgent = !strcmp(subject, "fault") || !strcmp(subject, "unit does not answer") || !strcmp(subject, "firmware problem");
    char title[96], tw[160], *data = NULL; /* tw: title as HTTP header (ASCII; ntfy decodes RFC 2047) */
    int st = 0;
    snprintf(title, sizeof title, "%s: %s", settings()->name, title_of(subject));
    esp_http_client_config_t hc = {.url = k.url, .method = HTTP_METHOD_POST, .timeout_ms = 15000,
                                   .crt_bundle_attach = esp_crt_bundle_attach};
    esp_http_client_handle_t c = esp_http_client_init(&hc);
    if (!c)
        return false;
    if (k.token[0]) {
        char a[112];
        snprintf(a, sizeof a, "Bearer %s", k.token);
        esp_http_client_set_header(c, "Authorization", a);
    }
    size_t len;
    if (k.format == HOOK_JSON) {
        size_t max = strlen(body) * 2 + 400;
        char *b = malloc(strlen(body) * 2 + 8), t[200], n[140], s[140];
        data = malloc(max);
        if (!b || !data) {
            free(b);
            goto out;
        }
        json_esc(b, strlen(body) * 2 + 8, body);
        json_esc(t, sizeof t, title);
        json_esc(n, sizeof n, settings()->name);
        json_esc(s, sizeof s, subject);
        snprintf(data, max, "{\"device\":\"%s\",\"event\":\"%s\",\"title\":\"%s\",\"urgent\":%s,\"message\":\"%s\"}", n, s, t,
                 urgent ? "true" : "false", b);
        free(b);
        esp_http_client_set_header(c, "Content-Type", "application/json");
        len = strlen(data);
    } else { /* ntfy: text body, title / priority / tags as headers (docs.ntfy.sh/publish) */
        esp_http_client_set_header(c, "Title", header_word(tw, sizeof tw, title) ? tw : "P300");
        esp_http_client_set_header(c, "Priority", urgent ? "high" : "default");
        esp_http_client_set_header(c, "Tags", urgent ? "warning" : "information_source");
        esp_http_client_set_header(c, "Content-Type", "text/plain; charset=utf-8");
        len = strlen(body);
    }
    esp_http_client_set_post_field(c, data ? data : body, (int)len);
    esp_err_t e = esp_http_client_perform(c);
    st = e == ESP_OK ? esp_http_client_get_status_code(c) : 0;
    if (st < 200 || st > 299) {
        xSemaphoreTake(lock, portMAX_DELAY);
        if (st)
            snprintf(last_error, sizeof last_error, "webhook: HTTP %d", st);
        else
            snprintf(last_error, sizeof last_error, "webhook: %s", esp_err_to_name(e));
        xSemaphoreGive(lock);
        ESP_LOGW(TAG, "%s", last_error);
    }
out:
    esp_http_client_cleanup(c);
    free(data);
    return st >= 200 && st <= 299;
}

/* all channels; true if one of them delivered */
static bool notify_send(const char *subject, const char *body)
{
    bool m = send_mail(subject, body);
    bool h = send_hook(subject, body);
    return m || h;
}

static void footer(char *b, size_t max)
{
    size_t o = strlen(b);
    snprintf(b + o, max - o, "\n--\n%s, Firmware %s, Betriebsart %s\n", settings()->name, esp_app_get_description()->version,
             device_mode());
}

static void update_problem(const char *what)
{
    /* buffers on the heap: on the stack (4 KB) they overflowed the notify task together with its own buffers, and
     * the module crashed 90 s after every start while a rolled back version was unreported (unit, 05.12.2026) */
    enum { BODY = 2400, ISSUE = 700, LINK = 2000, FW = 360, TITLE = 120 };
    struct { char body[BODY], issue_body[ISSUE], link[LINK], fw[FW], title[TITLE]; } *m = malloc(sizeof *m);
    if (!m)
        return;
    char *body = m->body, *issue_body = m->issue_body, *link = m->link, *fw = m->fw, *title = m->title;
    fw[0] = 0;
    device_avr_fw_json(fw, FW);
    snprintf(issue_body, ISSUE,
             "Gemeldet von einem P300-XIAO.\n\nProblem: %s\nInstallierte Firmware: %s\nBetriebsart: %s\n%s\n\n"
             "Bitte beschreibe, was passiert ist, und hänge bei Bedarf eine Sicherung ohne Passwörter an.",
             what, esp_app_get_description()->version, device_mode(), fw);
    snprintf(title, TITLE, "Gerätebericht: %s", what);
    issue_link(link, LINK, CONFIG_P300_UPDATE_REPO, title, issue_body);
    snprintf(body, BODY,
             "%s\n\nDie vorherige Firmware läuft wieder. Zum Melden diesen Link öffnen (GitHub-Konto nötig); das "
             "Issue ist mit den Versionen und dem Grund vorausgefüllt, dort kannst du Daten ergänzen:\n\n%s\n",
             what, link);
    footer(body, BODY);
    notify_send("firmware problem", body);
    free(m);
}

/* regular status mail: time of the last one is kept in NVS, so a restart does not send it again */
static void status_report(void)
{
    time_t now = time(NULL);
    if (!cfg.on_report || !net_time_valid())
        return;
    nvs_handle_t h;
    int64_t last = 0;
    if (nvs_open("notify", NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_get_i64(h, "report", &last);
    if (last && (int64_t)now - last < (int64_t)cfg.report_days * 86400) {
        nvs_close(h);
        return;
    }
    device_status s;
    device_get_status(&s);
    char *body = malloc(2400), list[1200], faults[400], next[MAINT_NAME] = "";
    if (body && s.online) {
        int cal = device_cal_result(), wd, hr;
        bool weekly = device_weekly_calibration(&wd, &hr);
        static const char *const DAY[] = {"Sonntag", "Montag", "Dienstag", "Mittwoch", "Donnerstag", "Freitag", "Samstag"};
        char wk[48] = "aus";
        if (weekly)
            snprintf(wk, sizeof wk, "%s %d:00", DAY[wd % 7], hr);
        uint32_t f = device_faults();
        device_fault_text(f, faults, sizeof faults);
        uint64_t due = maint_due_mask(list, sizeof list);
        int n_due = maint_due(next, sizeof next);
        snprintf(body, 2400,
                 "Status des Lüftungsgeräts\n\n"
                 "Betriebsstunden: %lu h\n"
                 "Filter-/Service-Countdown: noch %u h%s\n"
                 "Letzte Kalibrierung: %s\n"
                 "Wöchentliche Kalibrierung: %s\n"
                 "Störungen: %s\n\n"
                 "Fällige Wartungszähler: %s%s%s%s\n",
                 (unsigned long)s.hours, s.service_left_h, s.service_left_h ? "" : " (fällig: Filter wechseln, dann kalibrieren)",
                 cal == 1 ? "ok" : cal == 0 ? "FEHLGESCHLAGEN" : "noch keine", wk, f ? faults : "keine",
                 due ? "\n" : "keine", due ? list : "", !n_due && next[0] ? "\nAls Nächstes: " : "", !n_due ? next : "");
        footer(body, 2400);
        if (notify_send("status", body)) {
            nvs_set_i64(h, "report", (int64_t)now);
            nvs_commit(h);
        }
    }
    free(body);
    nvs_close(h);
}

static void task(void *arg)
{
    uint32_t last_faults = 0;
    uint64_t maint_sent = 0; /* bit per counter index already reported as due */
    int offline_s = 0;
    bool offline_sent = false;
    TickType_t last_mail[4] = {0};
    vTaskDelay(pdMS_TO_TICKS(90000)); /* let Wi-Fi, time and the unit settle */
    {
        char bad[32];
        if (cfg.on_update && selftest_bad_unreported(bad, sizeof bad)) {
            char what[112];
            snprintf(what, sizeof what, "Update auf %s wurde nach der Prüfung des Geräts zurückgenommen", bad);
            update_problem(what);
            selftest_mark_reported();
        }
    }
    for (;;) {
        TickType_t now = xTaskGetTickCount();
        bool may[4];
        for (int i = 0; i < 4; i++)
            may[i] = !last_mail[i] || now - last_mail[i] > pdMS_TO_TICKS(600000);
        device_status s;
        device_get_status(&s);
        /* faults */
        uint32_t f = s.online ? device_faults() : 0;
        if (cfg.on_fault && (f & ~last_faults) && may[0]) {
            char body[600], text[400];
            device_fault_text(f & ~last_faults, text, sizeof text);
            snprintf(body, sizeof body, "Neue Störung des Lüftungsgeräts: %s\n\nZustand: %s\n", text,
                     s.online ? "siehe Weboberfläche" : "Gerät antwortet nicht");
            footer(body, sizeof body);
            if (notify_send("fault", body))
                last_mail[0] = now;
        }
        last_faults = f;
        /* offline */
        offline_s = s.online ? 0 : offline_s + 30;
        if (cfg.on_offline && offline_s >= 600 && !offline_sent && may[1]) {
            char body[300];
            snprintf(body, sizeof body, "%s", strcmp(device_mode(), "avr")
                ? "Das Lüftungsgerät antwortet seit 10 Minuten nicht: ausgeschaltet, Stromausfall oder das Kabel zum "
                  "Gateway.\n"
                : "Das Lüftungsgerät (oder der AVR des Mainboards) antwortet seit 10 Minuten nicht.\n");
            footer(body, sizeof body);
            offline_sent = notify_send("unit does not answer", body);
            last_mail[1] = now;
        } else if (s.online && offline_sent) {
            char body[200] = "Das Lüftungsgerät antwortet wieder.\n";
            footer(body, sizeof body);
            notify_send("unit answers again", body);
            offline_sent = false;
        }
        /* maintenance */
        if (cfg.on_maint && may[2]) {
            char list[1200];
            uint64_t due = maint_due_mask(list, sizeof list);
            if (due & ~maint_sent) {
                char body[1500];
                snprintf(body, sizeof body, "Wartung fällig:\n%s\nNach der Arbeit in der Weboberfläche „Erledigt“ drücken "
                         "(Reiter „Wartung“).\n", list);
                footer(body, sizeof body);
                if (notify_send("maintenance due", body)) {
                    maint_sent |= due;
                    last_mail[2] = now;
                }
            }
            maint_sent &= due; /* reset counters can become due again */
        }
        /* AVR could not be flashed */
        char fw[360]; /* the JSON outgrew 200 bytes (backup_error): device_avr_fw_json() then gave nothing */
        if (cfg.on_update && may[3] && device_avr_fw_json(fw, sizeof fw) && strstr(fw, "flashing failed")) {
            static bool sent;
            if (!sent) {
                update_problem("der AVR des Mainboards konnte nicht geflasht werden");
                sent = true;
                last_mail[3] = now;
            }
        }
        status_report();
        vTaskDelay(pdMS_TO_TICKS(30000));
    }
}

void notify_start(void) { xTaskCreate(task, "notify", 12288, NULL, 2, NULL); /* TLS of the mail */ }

const char *notify_test(void)
{
    char body[300] = "Testnachricht der P300-Lüftung. Benachrichtigungen funktionieren.\n";
    footer(body, sizeof body);
    if (!cfg.enabled && !hook.on)
        return "Benachrichtigungen sind ausgeschaltet";
    bool m = cfg.enabled && send_mail("test", body), h = hook.on && send_hook("test", body);
    if ((cfg.enabled && !m) || (hook.on && !h))
        return last_error[0] ? last_error : "Senden fehlgeschlagen";
    (void)m, (void)h;
    return NULL;
}
