#include "selftest.h"

#include <stdio.h>
#include <string.h>

#include "device.h"
#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "net.h"
#include "cJSON.h"
#include "esp_partition.h"
#include "nvs.h"
#include "update.h"

static const char *TAG = "selftest";

#define BASIC_TIMEOUT_S 300
#define BASIC_STABLE_S 60
#define CAL_WINDOW_S (45 * 60) /* a calibration takes 5-15 min, the AVR gives up after 30 */

static char phase[24] = "none", result[64] = "";

static void nvs_set(const char *key, const char *str, int8_t i8, bool is_str)
{
    nvs_handle_t h;
    if (nvs_open("selftest", NVS_READWRITE, &h) != ESP_OK)
        return;
    if (is_str)
        nvs_set_str(h, key, str);
    else
        nvs_set_i8(h, key, i8);
    nvs_commit(h);
    nvs_close(h);
}

static int8_t nvs_i8(const char *key, int8_t def)
{
    nvs_handle_t h;
    int8_t v = def;
    if (nvs_open("selftest", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_i8(h, key, &v);
        nvs_close(h);
    }
    return v;
}

static void nvs_str(const char *key, char *out, size_t max)
{
    nvs_handle_t h;
    out[0] = 0;
    if (nvs_open("selftest", NVS_READONLY, &h) == ESP_OK) {
        size_t n = max;
        if (nvs_get_str(h, key, out, &n) != ESP_OK)
            out[0] = 0;
        nvs_close(h);
    }
}

void selftest_prepare(const char *new_version, bool with_calibration)
{
    nvs_set("pending", NULL, with_calibration ? 1 : 0, false);
    nvs_set("cal_before", NULL, (int8_t)device_cal_result(), false);
    nvs_set("new", new_version ? new_version : "", 0, true);
}

void selftest_clear_bad(void) { nvs_set("bad", "", 0, true); }

bool selftest_is_bad(const char *version)
{
    char bad[32];
    nvs_str("bad", bad, sizeof bad);
    return bad[0] && version && !strcmp(bad, version);
}

bool selftest_bad_unreported(char *version, size_t max)
{
    char bad[32], rep[32];
    nvs_str("bad", bad, sizeof bad);
    nvs_str("reported", rep, sizeof rep);
    if (!bad[0] || !strcmp(bad, rep))
        return false;
    snprintf(version, max, "%s", bad);
    return true;
}

void selftest_mark_reported(void)
{
    char bad[32];
    nvs_str("bad", bad, sizeof bad);
    nvs_set("reported", bad, 0, true);
}

size_t selftest_json(char *buf, size_t max)
{
    char bad[32];
    nvs_str("bad", bad, sizeof bad);
    int n = snprintf(buf, max, "{\"phase\":\"%s\",\"result\":\"%s\",\"bad_version\":\"%s\"}", phase, result, bad);
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

static void set(const char *p, const char *r)
{
    snprintf(phase, sizeof phase, "%s", p);
    snprintf(result, sizeof result, "%s", r ? r : "");
    if (r && *r)
        ESP_LOGW(TAG, "%s: %s", p, r);
}

static bool basic_ok(void)
{
    device_status s;
    bool valid = device_get_status(&s);
    bool net = net_setup_mode() || net_connected();
    /* gateway: the original may be switched off while the XIAO runs on its own supply (11.12.2026); then the network
     * alone decides, otherwise every update made with the unit off would be rolled back */
    if (strcmp(device_mode(), "avr"))
        return net;
    return valid && s.online && net;
}

/* The new firmware failed: the update firmware loads the previous version again and blocks this one. */
static void back_to_previous(const char *why)
{
    set("rolled back", why);
    ESP_LOGE(TAG, "%s: back to the previous version", why);
    upd_job j;
    update_job_load(&j);
    const esp_partition_t *up = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, NULL);
    if (!j.previous.tag[0] || !up) { /* e.g. the version before was an own build: nothing to go back to */
        nvs_set("bad", esp_app_get_description()->version, 0, true);
        set("failed", "check failed, but no previous version can be loaded: this firmware keeps running");
        j.state = UPD_IDLE;
        update_job_save(&j);
        esp_ota_mark_app_valid_cancel_rollback();
        return;
    }
    j.state = UPD_ROLLBACK;
    update_job_save(&j);
    if (esp_ota_set_boot_partition(up) == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }
}

static void passed(upd_job *j)
{
    j->state = UPD_IDLE;
    j->boots = 0;
    j->error[0] = 0;
    update_job_save(j);
    nvs_set("pending", NULL, 0, false);
}

static void task(void *arg)
{
    upd_job j;
    update_job_load(&j);
    if (j.bad[0]) { /* the update firmware went back to the previous version: block the failed one */
        nvs_set("bad", j.bad, 0, true);
        nvs_set("pending", NULL, 0, false);
        set("rolled back", j.bad);
        j.bad[0] = 0;
        j.state = UPD_IDLE;
        update_job_save(&j);
    }
    if (j.state != UPD_PENDING) { /* flashed over USB, restored, or already confirmed */
        esp_ota_mark_app_valid_cancel_rollback();
        vTaskDelete(NULL);
        return;
    }

    /* 1. basic check: the unit answers and the network is back */
    set("basic check", NULL);
    bool gateway = !strcmp(device_mode(), "gateway");
    int stable = 0;
    for (int t = 0; t < BASIC_TIMEOUT_S && stable < BASIC_STABLE_S; t++) {
        stable = basic_ok() ? stable + 1 : 0;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    if (stable < BASIC_STABLE_S) {
        back_to_previous("the unit or the network does not answer after the update");
        vTaskDelete(NULL);
        return;
    }
    /* From here on a crash no longer makes the bootloader fall back; the job stays "pending" until the end. */
    esp_ota_mark_app_valid_cancel_rollback();
    set("basic check", "passed");

    /* 2. calibration as test (automatic update on the new mainboard): start one, a failure means rollback */
    if (gateway || nvs_i8("pending", 0) != 1) {
        passed(&j);
        vTaskDelete(NULL);
        return;
    }
    int8_t before = nvs_i8("cal_before", -1);
    if (before != 1) { /* nothing to compare with: the unit was not calibrated before either */
        set("calibration check", "skipped: no successful calibration before the update");
        passed(&j);
        vTaskDelete(NULL);
        return;
    }
    set("calibration check", NULL);
    if (!device_busy()) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddTrueToObject(o, "calibrate_regular");
        const char *err = device_setup_apply(o);
        cJSON_Delete(o);
        if (err) { /* frost and the like: the user chose to update anyway, or the conditions changed meanwhile */
            set("calibration check", "skipped: calibration not possible now");
            passed(&j);
            vTaskDelete(NULL);
            return;
        }
    }
    bool seen = false;
    for (int t = 0; t < CAL_WINDOW_S; t += 5) {
        bool busy = device_busy();
        if (busy)
            seen = true;
        if (seen && !busy) {
            vTaskDelay(pdMS_TO_TICKS(10000)); /* let the result arrive */
            int r = device_cal_result();
            if (r == 0) {
                back_to_previous("calibration failed after the update");
                vTaskDelete(NULL);
                return;
            }
            set("calibration check", r == 1 ? "passed" : "no verdict");
            break;
        }
        if (!seen && t > 120) { /* started but never seen running: aborted at once */
            set("calibration check", "no verdict: the calibration did not run");
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
    passed(&j);
    vTaskDelete(NULL);
}

void selftest_start(void) { xTaskCreate(task, "selftest", 6144, NULL, 2, NULL); }
