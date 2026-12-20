#include "update.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "device.h"
#include "esp_app_desc.h"
#include "esp_crt_bundle.h"
#include "esp_partition.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "json_util.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include "mqtt.h"
#include "net.h"
#include "selftest.h"
#include "sdkconfig.h"
#include "settings.h"
#include "nvs.h"
#include "p300_regs.h"
#include "update_manifest.h"

static const char *TAG = "update";
#define UPDATE_FILE_KEY "xiao" /* one image for both modes (detected at start); release file p300-esp-xiao.bin */

#ifdef HAVE_UPDATE_KEY
extern const char key_pem_start[] asm("_binary_update_key_pem_start");
extern const char key_pem_end[] asm("_binary_update_key_pem_end");
#endif

static SemaphoreHandle_t busy;
static char latest[32];
static char state[24] = "idle";
static char error[96];
static update_manifest manifest;
static bool have_manifest;

bool update_key_present(void)
{
#ifdef HAVE_UPDATE_KEY
    return true;
#else
    return false;
#endif
}

static void set_state(const char *s, const char *err)
{
    if (s != state)
        snprintf(state, sizeof state, "%s", s);
    snprintf(error, sizeof error, "%s", err ? err : "");
    if (err)
        ESP_LOGW(TAG, "%s: %s", s, err);
    mqtt_publish_update();
}

/* ---------------------------------------------------------------- signature */
static bool verify(const uint8_t *msg, size_t len, const uint8_t *sig, size_t sig_len)
{
#ifdef HAVE_UPDATE_KEY
    /* update_key.pem may hold several public keys (one per YubiKey, keys never leave the token): any of them */
    static const char begin[] = "-----BEGIN PUBLIC KEY-----", end[] = "-----END PUBLIC KEY-----";
    uint8_t hash[32];
    mbedtls_sha256(msg, len, hash, 0);
    bool ok = false;
    const char *p = key_pem_start;
    while (!ok && (p = strstr(p, begin)) != NULL) {
        const char *e = strstr(p, end);
        if (!e)
            break;
        e += sizeof end - 1;
        char pem[300];
        size_t n = (size_t)(e - p);
        if (n < sizeof pem) {
            memcpy(pem, p, n);
            pem[n] = 0; /* PEM must end with NUL for mbedtls */
            mbedtls_pk_context pk;
            mbedtls_pk_init(&pk);
            ok = mbedtls_pk_parse_public_key(&pk, (const unsigned char *)pem, n + 1) == 0 &&
                 mbedtls_pk_verify(&pk, MBEDTLS_MD_SHA256, hash, sizeof hash, sig, sig_len) == 0;
            mbedtls_pk_free(&pk);
        }
        p = e;
    }
    return ok;
#else
    (void)msg, (void)len, (void)sig, (void)sig_len;
    return false;
#endif
}

/* ---------------------------------------------------------------- HTTPS download with redirects (GitHub) */
static esp_http_client_handle_t http_open(const char *url, int64_t *length)
{
    esp_http_client_config_t c = {
        .url = url,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .buffer_size = 4096, /* the redirect to the asset storage carries a long Location header */
        .buffer_size_tx = 2048,
        .timeout_ms = 15000,
        .user_agent = "p300-xiao",
    };
    esp_http_client_handle_t h = esp_http_client_init(&c);
    if (!h)
        return NULL;
    for (int i = 0; i < 6; i++) {
        if (esp_http_client_open(h, 0) != ESP_OK)
            break;
        *length = esp_http_client_fetch_headers(h);
        int status = esp_http_client_get_status_code(h);
        if (status == 200)
            return h;
        if (status < 300 || status >= 400 || esp_http_client_set_redirection(h) != ESP_OK)
            break;
        esp_http_client_close(h);
    }
    esp_http_client_cleanup(h);
    return NULL;
}

static char *http_get_small(const char *url, size_t max, size_t *len)
{
    int64_t n = 0;
    esp_http_client_handle_t h = http_open(url, &n);
    if (!h)
        return NULL;
    char *b = malloc(max + 1);
    size_t o = 0;
    int r;
    while (b && o < max && (r = esp_http_client_read(h, b + o, (int)(max - o))) > 0)
        o += (size_t)r;
    esp_http_client_cleanup(h);
    if (!b || !o) {
        free(b);
        return NULL;
    }
    b[o] = 0;
    *len = o;
    return b;
}

/* ---------------------------------------------------------------- check */
static bool check(void)
{
    if (!update_key_present()) {
        set_state("idle", "no update key built in: updates from GitHub disabled, only installation from an address");
        return false;
    }
    if (!net_connected()) {
        set_state("idle", "no network");
        return false;
    }
    set_state("checking", NULL);
    char url[160];
    size_t ml = 0, sl = 0;
    snprintf(url, sizeof url, "https://github.com/%s/releases/latest/download/p300-manifest.txt",
             CONFIG_P300_UPDATE_REPO);
    char *m = http_get_small(url, BUNDLE_MAX_MANIFEST, &ml);
    snprintf(url, sizeof url, "https://github.com/%s/releases/latest/download/p300-manifest.sig",
             CONFIG_P300_UPDATE_REPO);
    char *s = m ? http_get_small(url, BUNDLE_MAX_SIG, &sl) : NULL;
    bool ok = m && s && verify((const uint8_t *)m, ml, (const uint8_t *)s, sl) &&
              manifest_parse(m, ml, &manifest) && manifest_find(&manifest, UPDATE_FILE_KEY);
    free(m);
    free(s);
    if (!ok) {
        have_manifest = false;
        set_state("idle", "no valid signed release found");
        return false;
    }
    have_manifest = true;
    snprintf(latest, sizeof latest, "%s", manifest.version);
    if (selftest_is_bad(latest)) {
        set_state("current", "the latest release was rolled back after the check of the unit; waiting for a newer one");
        return false;
    }
    set_state(version_cmp(latest, esp_app_get_description()->version) > 0 ? "available" : "current", NULL);
    return true;
}

/* ---------------------------------------------------------------- update job for the update firmware */
bool update_job_load(upd_job *j)
{
    nvs_handle_t h;
    size_t len = sizeof *j;
    bool ok = false;
    if (nvs_open(UPD_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        ok = nvs_get_blob(h, UPD_NVS_KEY, j, &len) == ESP_OK && len == sizeof *j && j->magic == UPD_MAGIC;
        nvs_close(h);
    }
    if (!ok) {
        memset(j, 0, sizeof *j);
        j->magic = UPD_MAGIC;
    }
    return ok;
}

bool update_job_save(const upd_job *j)
{
    nvs_handle_t h;
    if (nvs_open(UPD_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
        return false;
    bool ok = nvs_set_blob(h, UPD_NVS_KEY, j, sizeof *j) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

static const esp_partition_t *updater_partition(void)
{
    const esp_partition_t *p = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, NULL);
    esp_app_desc_t d;
    return p && esp_ota_get_partition_description(p, &d) == ESP_OK ? p : NULL;
}

bool update_updater_present(void) { return updater_partition() != NULL; }

/* a release version "vX.Y.Z" without git suffix can be downloaded again by its tag */
static bool is_release(const char *v)
{
    return v[0] == 'v' && !strchr(v, '-');
}

/* The running firmware as "previous" of the job: what the update firmware loads again if the new one fails. Only a
 * released version can be fetched again; the digest of the running image pins its content. */
static void describe_running(upd_image *img, const char *file)
{
    memset(img, 0, sizeof *img);
    const char *v = esp_app_get_description()->version;
    if (!is_release(v))
        return;
    snprintf(img->tag, sizeof img->tag, "%s", v);
    snprintf(img->url, sizeof img->url, "https://github.com/%s/releases/download/%s/%s", CONFIG_P300_UPDATE_REPO, v, file);
    if (esp_partition_get_sha256(esp_ota_get_running_partition(), img->sha_image) == ESP_OK)
        img->have = UPD_HAVE_SHA_IMAGE;
}

/* Hands the installation over to the update firmware and restarts into it. Returns only on an error. */
static const char *run_updater(const upd_image *target, bool with_calibration)
{
    const esp_partition_t *up = updater_partition();
    if (!up)
        return "the update firmware is missing (partition ota_1): flash it once over USB";
    upd_job j;
    update_job_load(&j);
    j.state = UPD_INSTALL;
    j.dirty = 0;
    j.tries = 0;
    j.error[0] = 0;
    j.bad[0] = 0;
    j.target = *target;
    describe_running(&j.previous, "p300-esp-" UPDATE_FILE_KEY ".bin");
    j.gateway = !strcmp(device_mode(), "gateway");
    j.fb_tx = CONFIG_P300_FB_TX_GPIO;
    j.fb_rx = CONFIG_P300_FB_RX_GPIO;
    j.mb_tx = CONFIG_P300_MB_TX_GPIO;
    j.mb_rx = CONFIG_P300_MB_RX_GPIO;
    j.ant_external = settings()->antenna;
    j.ant_enable = CONFIG_P300_ANT_ENABLE_GPIO;
    j.ant_select = CONFIG_P300_ANT_SELECT_GPIO;
    if (!update_job_save(&j))
        return "cannot store the update job";
    selftest_prepare(target->tag, with_calibration);
    device_before_update();
    if (esp_ota_set_boot_partition(up) != ESP_OK)
        return "cannot start the update firmware";
    ESP_LOGW(TAG, "installing %s: restart into the update firmware%s", target->tag,
             j.previous.tag[0] ? "" : " (running version is no release: it cannot be restored automatically)");
    set_state("restarting", NULL);
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
    return NULL;
}

static upd_image custom;      /* installation from an address, see update_install_url() */
static volatile uint8_t job;  /* 1 check, 2 install the latest release, 3 install "custom" */
static bool with_cal; /* the pending installation is an automatic one: the calibration is part of its check */

static void install(void)
{
    bool auto_install = with_cal;
    with_cal = false;
    if (!check() && !(have_manifest && selftest_is_bad(latest) && !auto_install))
        return; /* a version that was rolled back is installed again only on request (button) */
    if (version_cmp(manifest.version, esp_app_get_description()->version) <= 0 && !selftest_is_bad(manifest.version))
        return;
    const manifest_file *f = manifest_find(&manifest, UPDATE_FILE_KEY);
    if (!f)
        return;
    if (device_busy()) {
        set_state("available", "calibration running, try again later");
        return;
    }
    upd_image t;
    memset(&t, 0, sizeof t);
    snprintf(t.tag, sizeof t.tag, "%s", manifest.version);
    snprintf(t.url, sizeof t.url, "https://github.com/%s/releases/download/%s/%s", CONFIG_P300_UPDATE_REPO,
             manifest.version, f->file);
    t.size = f->size;
    memcpy(t.sha_file, f->sha256, 32);
    t.have = UPD_HAVE_SIZE | UPD_HAVE_SHA_FILE;
    selftest_clear_bad();
    const char *err = run_updater(&t, auto_install);
    if (err)
        set_state("available", err);
}

/* Own build or a file in the local network: no signature, optional SHA-256. Only with "allow unsigned". */
const char *update_install_url(const char *url, const char *sha_hex)
{
    if (!settings()->allow_unsigned)
        return "enable \"allow unsigned\" in the settings first";
    if (strncmp(url, "http://", 7) && strncmp(url, "https://", 8))
        return "http:// or https:// address expected";
    if (device_busy())
        return "calibration running, try again later";
    upd_image t;
    memset(&t, 0, sizeof t);
    if (strlen(url) >= sizeof t.url)
        return "address too long";
    snprintf(t.tag, sizeof t.tag, "custom");
    snprintf(t.url, sizeof t.url, "%s", url);
    if (sha_hex && *sha_hex) {
        if (strlen(sha_hex) != 64 || hex_parse(sha_hex, t.sha_file, 32) != 32)
            return "SHA-256: 64 hex digits expected";
        t.have = UPD_HAVE_SHA_FILE;
    }
    if (!updater_partition())
        return "the update firmware is missing (partition ota_1): flash it once over USB";
    custom = t;
    job = 3; /* the update task restarts into the update firmware (the HTTP answer goes out first) */
    return NULL;
}

/* the weekly calibration cannot run now (limits of the AVR firmware: T4 >= 2 degC, T1 >= 0 degC, no frost cycle) */
static bool calibration_blocked(void)
{
    device_status s;
    if (strcmp(device_mode(), "avr") || !device_get_status(&s) || !s.online)
        return false;
    return s.t_c10[3] == DEV_T_UNKNOWN || s.t_c10[0] == DEV_T_UNKNOWN || s.t_c10[3] < 20 || s.t_c10[0] < 0 ||
           s.state == P300_ST_FROST || s.state == P300_ST_FROST_OFF || s.state == P300_ST_SUPPLY_COLD;
}

/* ---------------------------------------------------------------- tasks */

/* Hour of the automatic update: the set hour every day, or (UPDATE_HOUR_BEFORE_CAL) one hour before the weekly
 * calibration of the unit on its day, so that calibration checks the new firmware (selftest.h). */
static bool due(const struct tm *lt, bool *install_day)
{
    const app_settings *s = settings();
    *install_day = true;
    if (s->update_hour != UPDATE_HOUR_BEFORE_CAL)
        return lt->tm_hour == s->update_hour;
    int wd, h;
    if (!device_weekly_calibration(&wd, &h)) { /* no weekly calibration: daily at 3:00, no calibration check */
        return lt->tm_hour == 3;
    }
    int uh = h - 1, ud = wd;
    if (uh < 0) {
        uh = 23;
        ud = (wd + 6) % 7;
    }
    *install_day = lt->tm_wday == ud;
    return lt->tm_hour == uh; /* daily check at that hour, installation only on the calibration day */
}

static void task(void *arg)
{
    int last_day = -1;
    /* first check one minute after the start; an installation requested meanwhile (update_install_url) is not
     * overwritten and starts at once (before: lost when posted in the first minute, else up to 30 s late) */
    for (int i = 0; i < 600 && !job; i++)
        vTaskDelay(pdMS_TO_TICKS(100));
    if (!job)
        job = settings()->update_mode != UPDATE_OFF ? 1 : 0;
    for (;;) {
        if (job && xSemaphoreTake(busy, 0) == pdTRUE) {
            uint8_t j = job;
            job = 0;
            if (j == 3) {
                const char *err = run_updater(&custom, false);
                if (err)
                    set_state("idle", err);
            } else if (j == 2) {
                install();
            } else {
                check();
            }
            xSemaphoreGive(busy);
        }
        const app_settings *s = settings();
        if (s->update_mode != UPDATE_OFF && net_time_valid()) {
            time_t t = time(NULL);
            struct tm lt;
            localtime_r(&t, &lt);
            bool install_day;
            if (lt.tm_yday != last_day && due(&lt, &install_day)) {
                last_day = lt.tm_yday;
                bool inst = s->update_mode == UPDATE_AUTO && install_day;
                /* the calibration is the test of the new firmware. If it cannot run (frost), the setting decides:
                 * wait for the next window, or install anyway with the basic check only (urgent updates) */
                bool cal = s->update_hour == UPDATE_HOUR_BEFORE_CAL && !strcmp(device_mode(), "avr");
                if (inst && cal && calibration_blocked()) {
                    if (s->update_frost == UPDATE_FROST_POSTPONE) {
                        inst = false;
                        set_state(state, "automatic update postponed: the calibration cannot run now (frost)");
                    } else {
                        cal = false;
                    }
                }
                with_cal = inst && cal;
                job = inst ? 2 : 1; /* install() checks first */
            }
        }
        for (int i = 0; i < 300 && !job; i++) /* 30 s, but a new job starts within 100 ms */
            vTaskDelay(pdMS_TO_TICKS(100));
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void update_start(void)
{
    busy = xSemaphoreCreateMutex();
    upd_job j; /* what the update firmware reported at its last run */
    if (update_job_load(&j) && j.error[0]) {
        snprintf(error, sizeof error, "last update: %.70s", j.error);
        j.error[0] = 0;
        update_job_save(&j);
    }
    xTaskCreate(task, "update", 8192, NULL, 2, NULL);
}

bool update_check_async(void)
{
    job = 1;
    return true;
}

bool update_install_async(void)
{
    if (!update_key_present())
        return false;
    with_cal = false; /* by hand: basic check only */
    job = 2;
    return true;
}

size_t update_status_json(char *buf, size_t max)
{
    char e[200];
    json_esc(e, sizeof e, error);
    int n = snprintf(buf, max,
                     "{\"installed\":\"%s\",\"latest\":\"%s\",\"state\":\"%s\",\"error\":\"%s\",\"signed_updates\":%s,"
                     "\"updater\":%s,\"repo\":\"%s\"}",
                     esp_app_get_description()->version, latest, state, e, update_key_present() ? "true" : "false",
                     update_updater_present() ? "true" : "false", CONFIG_P300_UPDATE_REPO);
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

size_t update_ha_json(char *buf, size_t max)
{
    const char *inst = esp_app_get_description()->version;
    int n = snprintf(buf, max, "{\"installed_version\":\"%s\",\"latest_version\":\"%s\",\"in_progress\":%s}", inst,
                     latest[0] ? latest : inst, !strcmp(state, "installing") ? "true" : "false");
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

