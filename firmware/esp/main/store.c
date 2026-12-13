#include "store.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "auth.h"
#include "cJSON.h"
#include "device.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "json_util.h"
#include "maint.h"
#include "notify.h"
#include "net.h"
#include "settings.h"

static const char *TAG = "store";
static bool mounted;
static volatile bool app_changed;

void store_init(void)
{
    esp_vfs_spiffs_conf_t c = {.base_path = "/store", .partition_label = "storage", .max_files = 4,
                               .format_if_mount_failed = true};
    mounted = esp_vfs_spiffs_register(&c) == ESP_OK;
    if (!mounted)
        ESP_LOGE(TAG, "storage partition not mounted: no backup versions");
}

void store_settings_changed(void) { app_changed = true; }

/* ---------------------------------------------------------------- backup document */
char *backup_build(bool secrets, size_t *len)
{
    size_t max = 12288, o = 0;
    char *b = malloc(max);
    if (!b)
        return NULL;
    char ssid[200], pass[400] = "";
    json_esc(ssid, sizeof ssid, net_ssid());
    if (secrets)
        json_esc(pass, sizeof pass, net_password());
    char created[48] = ""; /* local time with offset, only with NTP time (ignored by the restore) */
    if (net_time_valid()) {
        time_t now = time(NULL);
        struct tm tm;
        localtime_r(&now, &tm);
        strftime(created, sizeof created, "\"created\":\"%Y-%m-%dT%H:%M:%S%z\",", &tm);
    }
    o += (size_t)snprintf(b + o, max - o,
                          "{\"format\":\"p300-backup\",\"version\":%d,%s\"firmware\":\"%s\",\"mode\":\"%s\","
                          "\"wifi\":{\"ssid\":\"%s\"%s%s%s},\"settings\":{",
                          BACKUP_VERSION, created, esp_app_get_description()->version, device_mode(), ssid,
                          secrets ? ",\"password\":\"" : "", pass, secrets ? "\"" : "");
    o += settings_json(b + o, max - o, secrets);
    if (o + 24 < max)
        o += (size_t)snprintf(b + o, max - o, "},\"maintenance\":");
    o += maint_backup_json(b + o, max - o);
    if (o + 16 < max)
        o += (size_t)snprintf(b + o, max - o, ",\"notify\":");
    o += notify_json(b + o, max - o, secrets);
    if (o + 16 < max)
        o += (size_t)snprintf(b + o, max - o, ",\"tokens\":");
    o += auth_backup_json(b + o, max - o);
    if (o + 2 < max) {
        size_t d = device_backup_json(b + o + 1, max - o - 2);
        if (d) {
            b[o] = ',';
            o += 1 + d;
        }
    }
    if (o + 2 >= max) {
        free(b);
        return NULL;
    }
    b[o++] = '}';
    b[o] = 0;
    *len = o;
    return b;
}

const char *backup_restore(const char *json, size_t len, unsigned flags)
{
    cJSON *root = cJSON_ParseWithLength(json, len);
    if (!root)
        return "no valid JSON";
    const char *err = NULL;
    const cJSON *fmt = cJSON_GetObjectItemCaseSensitive(root, "format");
    if (!cJSON_IsString(fmt) || strcmp(fmt->valuestring, "p300-backup")) {
        err = "not a P300 backup";
        goto out;
    }
    const cJSON *ver = cJSON_GetObjectItemCaseSensitive(root, "version");
    if (!cJSON_IsNumber(ver) || ver->valueint < 1 || ver->valueint > BACKUP_VERSION) {
        err = "backup format of a newer firmware: update first";
        goto out;
    }
    if (device_busy()) {
        err = "calibration running, try again later";
        goto out;
    }
    const cJSON *wifi = cJSON_GetObjectItemCaseSensitive(root, "wifi");
    const cJSON *ssid = cJSON_GetObjectItemCaseSensitive(wifi, "ssid");
    const cJSON *pass = cJSON_GetObjectItemCaseSensitive(wifi, "password");
    if (cJSON_IsString(ssid) && ssid->valuestring[0] && cJSON_IsString(pass))
        net_set_wifi(ssid->valuestring, pass->valuestring); /* without a password in the file the network is kept */
    const cJSON *st = cJSON_GetObjectItemCaseSensitive(root, "settings");
    if (cJSON_IsObject(st)) {
        app_settings keep;
        settings_get(&keep);
        if (!settings_from_json(st))
            err = "settings rejected";
        else if (!cJSON_GetObjectItemCaseSensitive(st, "mqtt_pass")) { /* file without secrets: keep the password */
            app_settings s;
            settings_get(&s);
            memcpy(s.mqtt_pass, keep.mqtt_pass, sizeof s.mqtt_pass);
            settings_set(&s);
        }
    }
    const cJSON *nt = cJSON_GetObjectItemCaseSensitive(root, "notify");
    if (cJSON_IsObject(nt))
        notify_set(nt); /* a file without secrets keeps the stored password */
    const cJSON *mt = cJSON_GetObjectItemCaseSensitive(root, "maintenance");
    if (cJSON_IsArray(mt))
        maint_restore(mt);
    const cJSON *tok = cJSON_GetObjectItemCaseSensitive(root, "tokens");
    if (!err && cJSON_IsArray(tok) && cJSON_GetArraySize(tok) > 0 && !auth_restore_json(tok))
        err = "tokens rejected";
    if (!err)
        err = device_restore(root, flags);
out:
    cJSON_Delete(root);
    return err;
}

/* ---------------------------------------------------------------- versions */
static uint32_t seq_of(const char *name)
{
    unsigned long s;
    char tail[8];
    return sscanf(name, "backup-%lu.%7s", &s, tail) == 2 && !strcmp(tail, "json") ? (uint32_t)s : 0;
}

static int list(uint32_t *seqs, int max)
{
    int n = 0;
    DIR *d = mounted ? opendir("/store") : NULL;
    if (!d)
        return 0;
    struct dirent *e;
    while ((e = readdir(d)) && n < max) {
        uint32_t s = seq_of(e->d_name);
        if (s)
            seqs[n++] = s;
    }
    closedir(d);
    for (int i = 1; i < n; i++) /* newest first */
        for (int k = i; k > 0 && seqs[k] > seqs[k - 1]; k--) {
            uint32_t t = seqs[k];
            seqs[k] = seqs[k - 1];
            seqs[k - 1] = t;
        }
    return n;
}

uint32_t store_latest(void)
{
    uint32_t s[STORE_VERSIONS + 8];
    return list(s, STORE_VERSIONS + 8) ? s[0] : 0;
}

size_t store_list_json(char *buf, size_t max)
{
    uint32_t s[STORE_VERSIONS + 8];
    int n = list(s, STORE_VERSIONS + 8);
    size_t o = (size_t)snprintf(buf, max, "[");
    for (int i = 0; i < n && o < max; i++) {
        char path[40];
        struct stat st;
        snprintf(path, sizeof path, "/store/backup-%lu.json", (unsigned long)s[i]);
        long size = stat(path, &st) == 0 ? (long)st.st_size : 0;
        o += (size_t)snprintf(buf + o, max - o, "%s{\"seq\":%lu,\"size\":%ld}", i ? "," : "", (unsigned long)s[i], size);
    }
    if (o + 2 < max)
        o += (size_t)snprintf(buf + o, max - o, "]");
    return o < max ? o : 0;
}

static char *read_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f)
        return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    char *b = n > 0 && n < 65536 ? malloc((size_t)n + 1) : NULL;
    if (b && fread(b, 1, (size_t)n, f) == (size_t)n) {
        b[n] = 0;
        *len = (size_t)n;
    } else {
        free(b);
        b = NULL;
    }
    fclose(f);
    return b;
}

char *store_read(uint32_t seq, size_t *len)
{
    char path[40];
    snprintf(path, sizeof path, "/store/backup-%lu.json", (unsigned long)seq);
    return read_file(path, len);
}

static bool save_version(void)
{
    size_t len;
    char *b = backup_build(false, &len);
    if (!b)
        return false;
    bool ok = false;
    uint32_t s[STORE_VERSIONS + 8];
    int n = list(s, STORE_VERSIONS + 8);
    uint32_t seq = n ? s[0] + 1 : 1;
    char path[40];
    snprintf(path, sizeof path, "/store/backup-%lu.json", (unsigned long)seq);
    FILE *f = fopen(path, "wb");
    if (f) {
        ok = fwrite(b, 1, len, f) == len;
        ok = fclose(f) == 0 && ok;
        ESP_LOGI(TAG, "backup version %lu (%u bytes)%s", (unsigned long)seq, (unsigned)len, ok ? "" : ": write error");
    }
    free(b);
    for (int i = STORE_VERSIONS - 1; i < n; i++) { /* keep STORE_VERSIONS including the new one */
        snprintf(path, sizeof path, "/store/backup-%lu.json", (unsigned long)s[i]);
        unlink(path);
    }
    return ok;
}

/* mode and settings CRC of the latest version: a gateway that was used on a new mainboard before (or got another
 * original) must store the data of this original at once, even though a version exists already */
static const char *STATE = "/store/state.bin";
static volatile bool current;

bool store_current(void) { return current; }

static bool state_matches(uint16_t crc)
{
    char want[16], have[16] = "";
    snprintf(want, sizeof want, "%s %04X", device_mode(), crc);
    FILE *f = fopen(STATE, "r");
    if (f) {
        size_t n = fread(have, 1, sizeof have - 1, f);
        have[n] = 0;
        fclose(f);
    }
    return !strcmp(want, have);
}

static void state_write(uint16_t crc)
{
    FILE *f = fopen(STATE, "w");
    if (f) {
        fprintf(f, "%s %04X", device_mode(), crc);
        fclose(f);
    }
}

static void task(void *arg)
{
    uint16_t last = 0;
    bool have_last = false;
    /* gateway: check every 5 s until the data of the original is stored (LED, migration); mainboard mode: first check
     * after 30 s, so the restore of a new AVR (device_avr.c) reads the stored version before a new one is written */
    const bool gw = !strcmp(device_mode(), "gateway");
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(gw && !current ? 5000 : 30000));
        if (!mounted)
            continue;
        bool valid;
        uint16_t crc = device_settings_crc(&valid);
        if (!valid) {
            current = false;
            continue;
        }
        if (!have_last) { /* first known state after a restart: a version only if none exists yet */
            have_last = true;
            last = crc;
            if (store_latest() && !app_changed && (!gw || state_matches(crc))) {
                current = true;
                continue;
            }
        } else if (crc == last && !app_changed) {
            current = true;
            continue;
        }
        last = crc;
        app_changed = false;
        current = save_version();
        if (current)
            state_write(crc);
    }
}

void store_task_start(void) { xTaskCreate(task, "store", 6144, NULL, 2, NULL); }

/* ---------------------------------------------------------------- data of an original mainboard */
void store_save_original(uint8_t part, const uint8_t *data, size_t len)
{
    if (!mounted || part > 1)
        return;
    FILE *f = fopen(part ? "/store/original-prog.bin" : "/store/original-regs.bin", "wb");
    if (f) {
        fwrite(data, 1, len, f);
        fclose(f);
    }
}

bool store_load_original(uint8_t *regs, uint8_t *prog, bool *prog_ok)
{
    size_t len;
    char *r = read_file("/store/original-regs.bin", &len);
    if (!r || len != 48) {
        free(r);
        return false;
    }
    memcpy(regs, r, 48);
    free(r);
    char *p = read_file("/store/original-prog.bin", &len);
    *prog_ok = p && len == 120;
    if (*prog_ok)
        memcpy(prog, p, 120);
    free(p);
    return true;
}
