/*
 * Capture of the internal variables of an original mainboard, see capture.h.
 *
 * File /store/capture.bin: header "P3C1", mask (u16 LE), interval (u16 LE); then one record per cycle:
 * time (u32 LE, Unix time if NTP is valid, else seconds since start with bit 31 set), then the 24 bytes of every
 * block in the mask, ascending (blocks 0/1 always).
 * /store/capture.run exists while a capture runs: after a restart of the module it continues (same file).
 */
#include "capture.h"

#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>

#include "device.h"
#include "esp_log.h"
#include "esp_spiffs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "net.h"
#include "p300_gateway.h"
#include "p300_regs.h"

static const char *TAG = "capture";
static const char *PATH = "/store/capture.bin";
static const char *RUN = "/store/capture.run"; /* while running: resumed after a restart of the module */

/* device_gateway.c */
bool gateway_scan_set(uint16_t mask, uint32_t interval_ms);
bool gateway_scan_get(uint32_t *seq, uint8_t *area, uint32_t *lost);

enum { ST_OFF, ST_ARMED, ST_RUNNING };
static SemaphoreHandle_t lock;
static uint8_t state;
static uint16_t mask, interval_s, minutes;
static bool on_cal;
static uint32_t cycles, bytes, lost0, lost, started_s, last_cal_s, seq_seen;
static char stop_reason[48];

static uint32_t up_s(void) { return (uint32_t)(esp_timer_get_time() / 1000000); }
static uint16_t full_mask(uint16_t m) { return (uint16_t)(m | 3u); }

static unsigned blocks_of(uint16_t m)
{
    unsigned n = 0;
    for (; m; m &= (uint16_t)(m - 1u))
        n++;
    return n;
}

static bool calibrating(void)
{
    int16_t st = device_read_reg(P300_REG_STATE);
    return st == P300_ST_CAL_INITIAL || st == P300_ST_CAL_WEEKLY;
}

static void finish(const char *why)
{
    gateway_scan_set(0, 0);
    remove(RUN);
    state = ST_OFF;
    snprintf(stop_reason, sizeof stop_reason, "%s", why);
    ESP_LOGI(TAG, "stopped: %s (%u cycles, %u bytes)", why, (unsigned)cycles, (unsigned)bytes);
}

static bool write_header(void)
{
    FILE *f = fopen(PATH, "wb");
    if (!f)
        return false;
    uint8_t h[8] = {'P', '3', 'C', '1', (uint8_t)mask, (uint8_t)(mask >> 8), (uint8_t)interval_s,
                    (uint8_t)(interval_s >> 8)};
    bool ok = fwrite(h, 1, sizeof h, f) == sizeof h;
    fclose(f);
    bytes = sizeof h;
    return ok;
}

static void begin_running(void)
{
    uint32_t l;
    gateway_scan_get(&seq_seen, NULL, &l);
    lost0 = l;
    started_s = up_s();
    state = ST_RUNNING;
    gateway_scan_set(full_mask(mask), (uint32_t)interval_s * 1000u);
    ESP_LOGI(TAG, "running: mask 0x%04X, every %u s", mask, interval_s);
}

/* run file: minutes limit and its end as Unix time (0 = none or no clock) */
static void write_run(void)
{
    FILE *f = fopen(RUN, "w");
    if (!f)
        return;
    long end = minutes && net_time_valid() ? (long)time(NULL) + (long)minutes * 60 : 0;
    fprintf(f, "%u %ld\n", (unsigned)minutes, end);
    fclose(f);
}

/* after a restart: continue a capture that was running (not one armed for a calibration) */
static void resume(void)
{
    FILE *f = fopen(RUN, "r");
    if (!f)
        return;
    unsigned mins = 0;
    long end = 0;
    bool ok = fscanf(f, "%u %ld", &mins, &end) == 2;
    fclose(f);
    if (!ok || !bytes || !interval_s) {
        remove(RUN);
        return;
    }
    minutes = (uint16_t)mins;
    on_cal = false;
    lost = 0;
    stop_reason[0] = 0;
    begin_running();
    if (minutes && end && net_time_valid()) { /* keep the original end */
        long left = end - (long)time(NULL);
        uint32_t done = left <= 0 ? (uint32_t)minutes * 60u : (uint32_t)minutes * 60u - (uint32_t)left;
        started_s = up_s() > done ? up_s() - done : 0;
    }
    ESP_LOGI(TAG, "resumed after a restart (%u cycles)", (unsigned)cycles);
}

static void append(const uint8_t *area)
{
    size_t total = 0, used = 0;
    if (esp_spiffs_info("storage", &total, &used) == ESP_OK && total - used < 32u * 1024u) {
        finish("storage almost full");
        return;
    }
    uint16_t m = full_mask(mask);
    size_t rec = 4u + 24u * blocks_of(m);
    if (bytes + rec > CAPTURE_MAX_BYTES) {
        finish("size limit reached");
        return;
    }
    uint8_t buf[4 + GW_SCAN_BYTES];
    time_t now = time(NULL);
    uint32_t t = net_time_valid() ? (uint32_t)now : (up_s() | 0x80000000u);
    memcpy(buf, &t, 4); /* little endian on the ESP32 */
    size_t o = 4;
    for (unsigned i = 0; i < GW_SCAN_BLOCKS; i++)
        if (m & (1u << i)) {
            memcpy(buf + o, area + 24u * i, 24);
            o += 24;
        }
    FILE *f = fopen(PATH, "ab");
    if (!f || fwrite(buf, 1, o, f) != o) {
        if (f)
            fclose(f);
        finish("write error");
        return;
    }
    fclose(f);
    bytes += (uint32_t)o;
    cycles++;
}

static void task(void *arg)
{
    static uint8_t area[GW_SCAN_BYTES];
    bool resumed = false;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(100));
        xSemaphoreTake(lock, portMAX_DELAY);
        if (!resumed && up_s() >= 20) { /* gateway polling and NTP time first */
            resumed = true;
            if (state == ST_OFF && !strcmp(device_mode(), "gateway"))
                resume();
        }
        if (state == ST_ARMED && calibrating())
            begin_running();
        if (state == ST_RUNNING) {
            uint32_t seq, l;
            if (gateway_scan_get(&seq, area, &l) && seq != seq_seen) {
                seq_seen = seq;
                lost = l - lost0;
                append(area);
            }
            uint32_t s = up_s();
            if (on_cal && calibrating())
                last_cal_s = s;
            if (state == ST_RUNNING && on_cal && s - last_cal_s > CAPTURE_TAIL_S)
                finish("calibration over");
            else if (state == ST_RUNNING && minutes && s - started_s >= (uint32_t)minutes * 60u)
                finish("time limit");
        }
        xSemaphoreGive(lock);
    }
}

void capture_start_task(void)
{
    lock = xSemaphoreCreateMutex();
    struct stat st;
    if (stat(PATH, &st) == 0) { /* capture of an earlier run: keep it for the download */
        bytes = (uint32_t)st.st_size;
        FILE *f = fopen(PATH, "rb");
        uint8_t h[8];
        if (f && fread(h, 1, 8, f) == 8 && !memcmp(h, "P3C1", 4)) {
            mask = (uint16_t)(h[4] | h[5] << 8);
            interval_s = (uint16_t)(h[6] | h[7] << 8);
            cycles = (bytes - 8u) / (4u + 24u * blocks_of(full_mask(mask)));
        }
        if (f)
            fclose(f);
        if (stat(RUN, &st) != 0)
            snprintf(stop_reason, sizeof stop_reason, "restart of the module");
    }
    xTaskCreate(task, "capture", 3072, NULL, 2, NULL);
}

const char *capture_start(uint16_t m, uint16_t iv, uint16_t mins, bool cal)
{
    if (strcmp(device_mode(), "gateway"))
        return "only in gateway mode (original mainboard)";
    if (iv < 1 || iv > 3600)
        return "interval 1-3600 s";
    if (m >> GW_SCAN_BLOCKS)
        return "mask: blocks 0-15";
    xSemaphoreTake(lock, portMAX_DELAY);
    gateway_scan_set(0, 0);
    mask = m ? m : CAPTURE_DEFAULT_MASK;
    interval_s = iv;
    minutes = mins;
    on_cal = cal;
    cycles = lost = 0;
    stop_reason[0] = 0;
    const char *err = NULL;
    if (!write_header()) {
        err = "storage not available";
        state = ST_OFF;
    } else if (cal) {
        last_cal_s = up_s();
        state = ST_ARMED;
        ESP_LOGI(TAG, "armed for the next calibration");
    } else {
        begin_running();
        write_run();
    }
    xSemaphoreGive(lock);
    return err;
}

void capture_stop(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state != ST_OFF)
        finish("stopped");
    xSemaphoreGive(lock);
}

void capture_clear(void)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    if (state != ST_OFF)
        finish("cleared");
    remove(PATH);
    cycles = bytes = lost = 0;
    stop_reason[0] = 0;
    xSemaphoreGive(lock);
}

size_t capture_status_json(char *buf, size_t max)
{
    static const char *NAMES[] = {"off", "armed", "running"};
    xSemaphoreTake(lock, portMAX_DELAY);
    int n = snprintf(buf, max,
                     "{\"state\":\"%s\",\"mask\":%u,\"interval\":%u,\"minutes\":%u,\"on_calibration\":%s,"
                     "\"cycles\":%u,\"lost\":%u,\"bytes\":%u,\"max_bytes\":%u,\"stop_reason\":\"%s\","
                     "\"available\":%s}",
                     NAMES[state], mask, interval_s, minutes, on_cal ? "true" : "false", (unsigned)cycles,
                     (unsigned)lost, (unsigned)bytes, CAPTURE_MAX_BYTES, stop_reason,
                     strcmp(device_mode(), "gateway") ? "false" : "true");
    xSemaphoreGive(lock);
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

bool capture_text(bool (*out)(void *ctx, const char *s, size_t n), void *ctx)
{
    FILE *f = fopen(PATH, "rb"); /* appends of a running capture only add whole records at the end */
    if (!f)
        return false;
    uint8_t h[8];
    if (fread(h, 1, 8, f) != 8 || memcmp(h, "P3C1", 4)) {
        fclose(f);
        return false;
    }
    uint16_t m = full_mask((uint16_t)(h[4] | h[5] << 8));
    char line[120];
    int n = snprintf(line, sizeof line, "# P300 gateway capture, mask 0x%04X, interval %u s\n", m,
                     (unsigned)(h[6] | h[7] << 8));
    bool ok = out(ctx, line, (size_t)n);
    uint8_t rec[4 + GW_SCAN_BYTES];
    size_t rl = 4u + 24u * blocks_of(m);
    while (ok && fread(rec, 1, rl, f) == rl) {
        uint32_t t;
        memcpy(&t, rec, 4);
        if (t & 0x80000000u) {
            n = snprintf(line, sizeof line, "# 1970-01-01 %02u:%02u:%02u (no clock: time since start)\n",
                         (unsigned)((t & 0x7FFFFFFFu) / 3600u % 24u), (unsigned)((t & 0x7FFFFFFFu) / 60u % 60u),
                         (unsigned)((t & 0x7FFFFFFFu) % 60u));
        } else {
            time_t tt = (time_t)t;
            struct tm lt;
            localtime_r(&tt, &lt);
            n = (int)strftime(line, sizeof line, "# %Y-%m-%d %H:%M:%S\n", &lt);
        }
        ok = out(ctx, line, (size_t)n);
        /* block 2 (0x0418) last: scan_werte.py writes a row when it sees it, so the row has this cycle's values */
        for (int pass = 0; ok && pass < 2; pass++) {
            size_t o = 4;
            for (unsigned i = 0; ok && i < GW_SCAN_BLOCKS; i++) {
                if (!(m & (1u << i)))
                    continue;
                const uint8_t *b = rec + o;
                o += 24;
                if ((i == 2) != (pass == 1))
                    continue;
                int k = snprintf(line, sizeof line, "# R %04X 12:", 0x0400u + 12u * i);
                for (int j = 0; j < 24; j++)
                    k += snprintf(line + k, sizeof line - (size_t)k, " %02X", b[j]);
                line[k++] = '\n';
                ok = out(ctx, line, (size_t)k);
            }
        }
    }
    fclose(f);
    return ok;
}
