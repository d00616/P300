/*
 * P300 update firmware (partition ota_1). It can only download: it executes the update job the main firmware left in
 * NVS (../../lib/update_job.h), writes the image into ota_0, compares the checksum and starts it. If the new main
 * firmware fails, the previous version is loaded again and the failed one is noted for the main firmware.
 *
 * While it runs there is no web UI, no MQTT and no Zigbee. The ventilation is not affected (AVR or original
 * mainboard control it). In gateway mode the bytes between remote control and original mainboard are passed through,
 * so the remote control keeps working.
 */
#include <stdio.h>
#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_event.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "mbedtls/sha256.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "update_job.h"

static const char *TAG = "updater";

#define TRIES_BEFORE_WRITE 5  /* nothing overwritten yet: give up and keep the running main firmware */
#define TRIES_PER_IMAGE 10    /* ota_0 overwritten: after this many failures try the other image */
#define RETRY_S 30

static upd_job job;
static EventGroupHandle_t ev;
#define EV_IP 1

/* ---------------------------------------------------------------- job */
static bool job_load(void)
{
    nvs_handle_t h;
    size_t len = sizeof job;
    bool ok = false;
    if (nvs_open(UPD_NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK) {
        ok = nvs_get_blob(h, UPD_NVS_KEY, &job, &len) == ESP_OK && len == sizeof job && job.magic == UPD_MAGIC;
        nvs_close(h);
    }
    if (!ok) {
        memset(&job, 0, sizeof job);
        job.magic = UPD_MAGIC;
    }
    return ok;
}

static void job_save(void)
{
    nvs_handle_t h;
    if (nvs_open(UPD_NVS_NAMESPACE, NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_blob(h, UPD_NVS_KEY, &job, sizeof job);
    nvs_commit(h);
    nvs_close(h);
}

static void job_error(const char *e)
{
    snprintf(job.error, sizeof job.error, "%s", e);
    ESP_LOGW(TAG, "%s", e);
    job_save();
}

/* ---------------------------------------------------------------- Wi-Fi (network of the main firmware) */
static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && (id == WIFI_EVENT_STA_START || id == WIFI_EVENT_STA_DISCONNECTED)) {
        xEventGroupClearBits(ev, EV_IP);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(ev, EV_IP);
    }
}

static bool wifi_start(void)
{
    char ssid[33] = "", pass[65] = "";
    nvs_handle_t h;
    if (nvs_open("net", NVS_READONLY, &h) != ESP_OK)
        return false;
    size_t ls = sizeof ssid, lp = sizeof pass;
    bool ok = nvs_get_str(h, "ssid", ssid, &ls) == ESP_OK && nvs_get_str(h, "pass", pass, &lp) == ESP_OK && ssid[0];
    nvs_close(h);
    if (!ok)
        return false;
    if (job.magic == UPD_MAGIC && job.ant_enable >= 0 && job.ant_select >= 0 && (job.ant_enable || job.ant_select)) {
        /* same antenna as the main firmware: with the external one fitted in the unit the other may not reach */
        gpio_reset_pin(job.ant_enable);
        gpio_set_direction(job.ant_enable, GPIO_MODE_OUTPUT);
        gpio_set_level(job.ant_enable, 0);
        gpio_reset_pin(job.ant_select);
        gpio_set_direction(job.ant_select, GPIO_MODE_OUTPUT);
        gpio_set_level(job.ant_select, job.ant_external ? 1 : 0);
    }
    ev = xEventGroupCreate();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&cfg) != ESP_OK)
        return false;
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL);
    wifi_config_t wc = {0};
    strncpy((char *)wc.sta.ssid, ssid, sizeof wc.sta.ssid);
    strncpy((char *)wc.sta.password, pass, sizeof wc.sta.password);
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wc);
    return esp_wifi_start() == ESP_OK;
}

static bool wifi_wait(int seconds)
{
    return (xEventGroupWaitBits(ev, EV_IP, pdFALSE, pdTRUE, pdMS_TO_TICKS(seconds * 1000)) & EV_IP) != 0;
}

/* ---------------------------------------------------------------- gateway: transparent bridge */
static void bridge_task(void *arg)
{
    const uart_config_t cfg = {.baud_rate = 4800, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE,
                               .stop_bits = UART_STOP_BITS_1, .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                               .source_clk = UART_SCLK_DEFAULT};
    const int tx[2] = {job.fb_tx, job.mb_tx}, rx[2] = {job.fb_rx, job.mb_rx};
    for (int i = 0; i < 2; i++) {
        if (uart_driver_install(i, 512, 512, 0, NULL, 0) != ESP_OK || uart_param_config(i, &cfg) != ESP_OK ||
            uart_set_pin(i, tx[i], rx[i], UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
            vTaskDelete(NULL);
            return;
        }
        gpio_pullup_en(rx[i]);
    }
    uint8_t b[64];
    for (;;) { /* UART 0 = remote control, UART 1 = original mainboard */
        int n = uart_read_bytes(0, b, sizeof b, 0);
        if (n > 0)
            uart_write_bytes(1, b, (size_t)n);
        n = uart_read_bytes(1, b, sizeof b, 0);
        if (n > 0)
            uart_write_bytes(0, b, (size_t)n);
        vTaskDelay(1);
    }
}

/* ---------------------------------------------------------------- download into ota_0 */
static esp_http_client_handle_t http_open(const char *url)
{
    esp_http_client_config_t c = {
        .url = url,
        .buffer_size = 4096, /* the redirect of GitHub to its asset storage carries a long Location header */
        .buffer_size_tx = 2048,
        .timeout_ms = 15000,
        .user_agent = "p300-updater",
    };
    esp_http_client_handle_t h = esp_http_client_init(&c);
    if (!h)
        return NULL;
    for (int i = 0; i < 6; i++) {
        if (esp_http_client_open(h, 0) != ESP_OK)
            break;
        esp_http_client_fetch_headers(h);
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

/* NULL = installed and verified; otherwise the error. *wrote: the partition was touched. */
static const char *install(const upd_image *img, const esp_partition_t *part, bool *wrote)
{
    *wrote = false;
    if (!img->tag[0] || !img->url[0])
        return "no image known";
    esp_http_client_handle_t h = http_open(img->url);
    if (!h)
        return "download: no connection or file not found";
    static uint8_t buf[4096];
    esp_ota_handle_t ota;
    mbedtls_sha256_context sha;
    const char *err = NULL;
    size_t total = 0;
    int r = 0;
    job.dirty = 1; /* from here on ota_0 is not usable until an image is complete */
    job_save();
    *wrote = true;
    if (esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &ota) != ESP_OK) {
        esp_http_client_cleanup(h);
        return "cannot open the partition";
    }
    mbedtls_sha256_init(&sha);
    mbedtls_sha256_starts(&sha, 0);
    while (!err && (r = esp_http_client_read(h, (char *)buf, sizeof buf)) > 0) {
        mbedtls_sha256_update(&sha, buf, (size_t)r);
        total += (size_t)r;
        if (total > part->size || esp_ota_write(ota, buf, (size_t)r) != ESP_OK)
            err = "flash write failed or image too large";
    }
    uint8_t digest[32];
    mbedtls_sha256_finish(&sha, digest);
    mbedtls_sha256_free(&sha);
    esp_http_client_cleanup(h);
    if (!err && r < 0)
        err = "download interrupted";
    if (!err && (img->have & UPD_HAVE_SIZE) && total != img->size)
        err = "size differs from the job";
    if (!err && (img->have & UPD_HAVE_SHA_FILE) && memcmp(digest, img->sha_file, 32))
        err = "checksum differs from the job";
    if (err) {
        esp_ota_abort(ota);
        return err;
    }
    if (esp_ota_end(ota) != ESP_OK) /* checks the image format and the digest the image carries */
        return "image invalid";
    if ((img->have & UPD_HAVE_SHA_IMAGE) &&
        (esp_partition_get_sha256(part, digest) != ESP_OK || memcmp(digest, img->sha_image, 32)))
        return "image digest differs from the job";
    return NULL;
}

static void start_main(const esp_partition_t *part)
{
    if (esp_ota_set_boot_partition(part) == ESP_OK) {
        ESP_LOGW(TAG, "starting the main firmware");
        vTaskDelay(pdMS_TO_TICKS(200));
        esp_restart();
    }
    job_error("the main firmware cannot be started");
}

void app_main(void)
{
    esp_ota_mark_app_valid_cancel_rollback(); /* a reset while updating must start this firmware again */
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }
    job_load();
    const esp_partition_t *main_part = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_0, NULL);
    if (!main_part) {
        ESP_LOGE(TAG, "no partition ota_0");
        return;
    }
    if (job.gateway)
        xTaskCreate(bridge_task, "bridge", 3072, NULL, 10, NULL);

    /* The new firmware was on trial and the supply failed before it could confirm itself: the bootloader gave up on
     * it and started this firmware, but the image is intact and not to blame. Start it again instead of undoing the
     * update (limited, in case the new firmware itself causes the resets). */
    esp_reset_reason_t why = esp_reset_reason();
    if (job.state == UPD_PENDING && !job.dirty && job.boots < 3 &&
        (why == ESP_RST_POWERON || why == ESP_RST_BROWNOUT || why == ESP_RST_EXT)) {
        esp_app_desc_t d;
        if (esp_ota_get_partition_description(main_part, &d) == ESP_OK) {
            job.boots++;
            job_save();
            ESP_LOGW(TAG, "power failure during the trial of %s: starting it again (%u)", job.target.tag, job.boots);
            start_main(main_part);
        }
    }

    /* what is to be done */
    bool rollback = job.state == UPD_PENDING || job.state == UPD_ROLLBACK;
    if (job.state == UPD_IDLE && !job.dirty) {
        esp_app_desc_t d; /* started without a job (first flash, or the bootloader fell back): is the image usable? */
        if (esp_ota_get_partition_description(main_part, &d) == ESP_OK)
            start_main(main_part);
        rollback = true; /* damaged: repair it from the last known version */
    }
    if (rollback && job.target.tag[0] && job.state != UPD_IDLE)
        snprintf(job.bad, sizeof job.bad, "%s", job.target.tag);
    bool want_target = !rollback;
    job.tries = 0;
    job_save();

    if (!wifi_start())
        job_error("no Wi-Fi network stored");
    for (;;) {
        const upd_image *img = want_target ? &job.target : &job.previous;
        const char *err = "no network";
        bool wrote = false;
        if (ev && wifi_wait(60))
            err = install(img, main_part, &wrote);
        if (!err) {
            job.dirty = 0;
            job.tries = 0;
            job.error[0] = 0;
            job.state = want_target ? UPD_PENDING : UPD_IDLE;
            job.boots = 0;
            job_save();
            start_main(main_part);
        }
        job.tries++;
        job_error(err);
        if (!job.dirty && job.tries >= TRIES_BEFORE_WRITE) {
            /* nothing was overwritten: the main firmware as it was keeps running and reports the error */
            job.state = UPD_IDLE;
            job.bad[0] = 0;
            job_save();
            start_main(main_part);
        }
        if (job.dirty && job.tries >= TRIES_PER_IMAGE) { /* try the other image; never stop while ota_0 is unusable */
            if (want_target && job.previous.tag[0]) {
                snprintf(job.bad, sizeof job.bad, "%s", job.target.tag);
                want_target = false;
            } else if (!want_target && job.target.tag[0] && job.state == UPD_INSTALL) {
                want_target = true;
            }
            job.tries = 0;
            job_save();
        }
        vTaskDelay(pdMS_TO_TICKS(RETRY_S * 1000));
    }
}
