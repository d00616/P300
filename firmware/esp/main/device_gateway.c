/*
 * Gateway mode: two UARTs at 4800 8N1. The logic is lib/p300_gateway.c (host-tested); here only the byte transport
 * with time stamps, one task, and a mutex for the access from the web server.
 */
#include <stdio.h>
#include <string.h>

#include "device_ops.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "cJSON.h"
#include "crc.h"
#include "esp_log.h"
#include "json_util.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "modbus_rtu.h"
#include "p300_gateway.h"
#include "p300_level.h"
#include "protocol.h"
#include "sdkconfig.h"
#include "net.h"
#include "nvs.h"
#include "settings.h"
#include <time.h>

static const char *TAG = "gateway";

#define UART_FB UART_NUM_0
#define UART_MB UART_NUM_1

static p300_gw gw;
static uint32_t mb_bytes; /* bytes heard from the mainboard side (diagnosis) */
bool gw_test_ack;         /* gateway test: the AVR acknowledged CMD_GATEWAY_TEST (device.c) */
static bool gw_test; /* gateway test on the new mainboard (device.c): other pins */
static SemaphoreHandle_t lock;
static mb_rx rx_fb, rx_mb;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static void uart_setup(uart_port_t port, int tx, int rx)
{
    const uart_config_t cfg = {
        .baud_rate = 4800,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(port, 512, 512, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(port, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(port, tx, rx, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    gpio_pullup_en(rx); /* idle high while the other side is not powered */
}

static void feed(uart_port_t port, mb_rx *rx, uint32_t now)
{
    uint8_t buf[64];
    int n;
    while ((n = uart_read_bytes(port, buf, sizeof buf, 0)) > 0) {
        if (port == UART_MB)
            mb_bytes += (uint32_t)n;
        for (int i = 0; i < n; i++)
            mb_rx_byte(rx, buf[i], now);
    }
}

/* The original has a clock without battery-backed date (weekday, hour, minute: Reg 2-4) and runs the timer programs
 * and the weekly calibration after it. Set it from NTP like the remote control does (one write of Reg 2-4,
 * modbus.md "Setting the clock"), when it is off by more than a minute or shows another weekday; written right
 * after a minute change. Covers DST changes and a clock lost in a power cut.
 * Called with the lock held. */
static void clock_sync(uint32_t now)
{
    static uint32_t next_ms, last_write_ms;
    static bool written, due;
    if ((int32_t)(now - next_ms) < 0)
        return;
    next_ms = now + 1000;
    if (!net_time_valid() || !gw.regs_valid || !gw_online(&gw, now))
        return;
    time_t t = time(NULL);
    struct tm lt;
    localtime_r(&t, &lt);
    uint8_t v[3] = {(uint8_t)(lt.tm_wday ? 1u << (lt.tm_wday - 1) : 64u), (uint8_t)lt.tm_hour, (uint8_t)lt.tm_min};
    if (due && lt.tm_sec <= 2) { /* right after the minute change: the seconds of the original start about in step */
        due = false;
        if (written && now - last_write_ms < 600000u)
            return; /* at most every 10 min, should the original not take it */
        if (gw_write(&gw, P300_REG_WEEKDAY, v, 3)) {
            written = true;
            last_write_ms = now;
            ESP_LOGI(TAG, "clock of the original %02X %02u:%02u -> %02X %02u:%02u", gw.regs[P300_REG_WEEKDAY],
                     gw.regs[P300_REG_HOUR], gw.regs[P300_REG_MINUTE], v[0], v[1], v[2]);
        }
        return;
    }
    if (lt.tm_sec < 15 || lt.tm_sec > 50)
        return; /* the original lags some seconds (seen 10 s after a power-up) and Reg 0-23 are a second old */
    /* off by more than one minute, or another weekday: then set it at the next minute change */
    int mine = lt.tm_hour * 60 + lt.tm_min, theirs = gw.regs[P300_REG_HOUR] * 60 + gw.regs[P300_REG_MINUTE];
    int d = mine - theirs;
    if (d < 0)
        d = -d;
    if (gw.regs[P300_REG_WEEKDAY] != v[0] && !(mine == 0 || theirs == 0)) /* weekday changes at midnight */
        due = true;
    else if (d > 1 && d < 1439)
        due = true;
}

/* Timer programs over midnight (end before start, e.g. 20:00-06:10): the original skips them completely, start and
 * end (code 0x31F3-0x320A: only end > start counts; P300-ESP32 docs/firmware-analyse.md). The XIAO runs them in
 * gateway mode itself: at the start minute on a set day it saves the level and sets the one of the program, at the
 * end minute on the following day it sets the saved level again, unless the level was changed in between. The
 * running program is kept in NVS, so a restart of the module in the night does not lose it.
 * Called with the lock held. */
typedef struct {
    int8_t prog;   /* running program over midnight, -1 none */
    uint8_t saved; /* Reg 0 before it */
    uint8_t level; /* Reg 0 set by it */
} night_state;
static night_state night = {-1, 0, 0};

static void night_save(void)
{
    nvs_handle_t h;
    if (nvs_open("gwnight", NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_blob(h, "s", &night, sizeof night);
    nvs_commit(h);
    nvs_close(h);
}

static void night_load(void)
{
    nvs_handle_t h;
    size_t len = sizeof night;
    if (nvs_open("gwnight", NVS_READONLY, &h) != ESP_OK)
        return;
    if (nvs_get_blob(h, "s", &night, &len) != ESP_OK || len != sizeof night)
        night.prog = -1;
    nvs_close(h);
}

static void night_programs(uint32_t now)
{
    static int last_min = -1;
    if (!net_time_valid() || !gw.regs_valid || !gw.prog_valid || !gw_online(&gw, now))
        return;
    time_t t = time(NULL);
    struct tm lt;
    localtime_r(&t, &lt);
    int m = lt.tm_hour * 60 + lt.tm_min;
    if (m == last_min || lt.tm_sec > 30)
        return; /* once per minute, early in it */
    last_min = m;
    uint8_t today = (uint8_t)(lt.tm_wday ? 1u << (lt.tm_wday - 1) : 64u); /* Monday = 1 ... Sunday = 64 */
    uint8_t yesterday = (uint8_t)(today == 1 ? 64 : today >> 1);
    uint8_t cur = gw.regs[P300_REG_LEVEL];
    if (night.prog >= 0) {
        const uint8_t *p = gw.prog + night.prog * P300_PROG_SIZE;
        bool gone = !p[P300_PROG_DAYS] || p[P300_PROG_END_H] * 60 + p[P300_PROG_END_M] >= p[P300_PROG_START_H] * 60 + p[P300_PROG_START_M];
        if (gone || ((p[P300_PROG_DAYS] & yesterday) && p[P300_PROG_END_H] == lt.tm_hour && p[P300_PROG_END_M] == lt.tm_min)) {
            if (cur == night.level && gw_write(&gw, P300_REG_LEVEL, &night.saved, 1))
                ESP_LOGI(TAG, "program %d over midnight ends: level %u", night.prog + 1, night.saved);
            night.prog = -1;
            night_save();
        } else if (cur != night.level) {
            night.prog = -1; /* level changed by hand: the program is over, like on the original */
            night_save();
        }
        return;
    }
    for (int i = 0; i < P300_PROGRAMS; i++) {
        const uint8_t *p = gw.prog + i * P300_PROG_SIZE;
        uint8_t lv = p[P300_PROG_LEVEL];
        if (!(p[P300_PROG_DAYS] & today) || p[P300_PROG_START_H] != lt.tm_hour || p[P300_PROG_START_M] != lt.tm_min)
            continue;
        if (p[P300_PROG_END_H] * 60 + p[P300_PROG_END_M] >= p[P300_PROG_START_H] * 60 + p[P300_PROG_START_M])
            continue; /* the original runs it */
        if (!(lv <= 3 || lv == P300_LEVEL_1F) || (gw.regs[P300_REG_BYPASS_PROG] & 0x7F) == P300_REG30_PROGRAM)
            continue; /* a program of the original runs: leave it */
        if (gw_write(&gw, P300_REG_LEVEL, &lv, 1)) {
            night = (night_state){(int8_t)i, cur, lv};
            night_save();
            ESP_LOGI(TAG, "program %d over midnight starts: level %u -> %u", i + 1, cur, lv);
        }
        return;
    }
}

/* The original counts its operating hours in 16 bit (Reg 45/46) and starts again at 0 after 65 535 h (seen
 * 03.12.2026: 60 239 h shown, about 125 775 h real, P300-ESP32 docs/modbus-register.md). An overflow seen while
 * running is counted in the settings (hours_wraps); one while the XIAO was off is entered in the web UI. */
static void hours_wrap_check(uint32_t now)
{
    static uint32_t next_ms;
    static int32_t last = -1;
    if ((int32_t)(now - next_ms) < 0 || !gw.regs_valid || !gw_online(&gw, now))
        return;
    next_ms = now + 10000;
    int32_t raw = gw.regs[P300_REG_HOURS] << 8 | gw.regs[P300_REG_HOURS + 1];
    if (last >= 65000 && raw < 1000) {
        app_settings c;
        settings_get(&c);
        if (c.hours_wraps < 15) {
            c.hours_wraps++;
            settings_set(&c);
            ESP_LOGI(TAG, "operating hours of the original overflowed: %u overflows", c.hours_wraps);
        }
    }
    last = raw;
}

static void task(void *arg)
{
    static uint8_t frame[MB_MAX_FRAME], out[MB_MAX_FRAME];
    for (;;) {
        uint32_t now = now_ms();
        feed(UART_FB, &rx_fb, now);
        feed(UART_MB, &rx_mb, now);
        xSemaphoreTake(lock, portMAX_DELAY);
        uint16_t n = mb_rx_frame(&rx_fb, now);
        if (n) {
            memcpy(frame, rx_fb.buf, n);
            uint16_t r = gw_fb_request(&gw, frame, n, out, sizeof out, now);
            if (r)
                uart_write_bytes(UART_FB, out, r);
        }
        n = mb_rx_frame(&rx_mb, now);
        if (n) {
            memcpy(frame, rx_mb.buf, n);
            uint16_t r = gw_mainboard_rx(&gw, frame, n, out, sizeof out, now);
            if (r)
                uart_write_bytes(UART_FB, out, r); /* answer to a forwarded request of the remote control */
        }
        clock_sync(now);
        hours_wrap_check(now);
        night_programs(now);
        n = gw_mainboard_tx(&gw, out, now);
        xSemaphoreGive(lock);
        if (n)
            uart_write_bytes(UART_MB, out, n);
        vTaskDelay(1);
    }
}

static void gw_start(void)
{
    lock = xSemaphoreCreateMutex();
    night_load();
    gw_init(&gw, now_ms());
    /* the same pins in both cases: mainboard side D6/D7 (original COM, or in the gateway test the AVR, which plays
     * the original on its XIAO link), remote control D8/D9 (in the gateway test wired to J17 instead of J9) */
    uart_setup(UART_FB, CONFIG_P300_FB_TX_GPIO, CONFIG_P300_FB_RX_GPIO);
    uart_setup(UART_MB, CONFIG_P300_MB_TX_GPIO, CONFIG_P300_MB_RX_GPIO);
    ESP_LOGI(TAG, "%sremote control on GPIO %d/%d, mainboard on GPIO %d/%d", gw_test ? "gateway test: " : "",
             CONFIG_P300_FB_TX_GPIO, CONFIG_P300_FB_RX_GPIO, CONFIG_P300_MB_TX_GPIO, CONFIG_P300_MB_RX_GPIO);
    xTaskCreate(task, "gateway", 4096, NULL, configMAX_PRIORITIES - 2, NULL);
}

/* Gateway test on the new mainboard (device.c): mainboard side on the AVR link, no remote control side */
void gateway_test_start(void)
{
    gw_test = true;
    gw_start();
}

/* capture of the internal variables (capture.c); false outside gateway mode */
bool gateway_scan_set(uint16_t mask, uint32_t interval_ms)
{
    if (!lock)
        return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    gw_scan(&gw, mask, interval_ms, now_ms());
    xSemaphoreGive(lock);
    return true;
}

bool gateway_scan_get(uint32_t *seq, uint8_t *area, uint32_t *lost)
{
    if (!lock)
        return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    *seq = gw.scan_seq;
    *lost = gw.scan_lost;
    if (area)
        memcpy(area, gw.scan_area, sizeof gw.scan_area);
    xSemaphoreGive(lock);
    return true;
}

static size_t gw_avr_fw_json(char *buf, size_t max) { (void)buf, (void)max; return 0; }

static int16_t gw_read_reg(uint16_t a)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    int16_t v = gw_read(&gw, a);
    xSemaphoreGive(lock);
    return v;
}

static bool gw_write_regs(uint16_t a, const uint8_t *vals, uint8_t n)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = gw_write(&gw, a, vals, n);
    xSemaphoreGive(lock);
    return ok;
}

static bool gw_set_level(uint8_t user)
{
    uint8_t v = p300_reg_level(user);
    return v != 0xFF && gw_write_regs(P300_REG_LEVEL, &v, 1);
}

static bool gw_get_status(device_status *s)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool valid = gw.regs_valid;
    device_status_from_regs(valid ? gw.regs : NULL, s);
    if (valid && night.prog >= 0)
        s->program = night.prog; /* program over midnight run by the XIAO */
    if (valid)
        s->hours += 65536u * settings()->hours_wraps;
    s->online = gw_online(&gw, now_ms());
    xSemaphoreGive(lock);
    return valid;
}

static uint16_t gw_settings_crc(bool *valid)
{
    /* settings of the original: base flow, radio address, fireplace, bypass limits, standby hours, programs */
    static const uint8_t REGS[] = {P300_REG_BASE_FLOW, P300_REG_RADIO_HI, P300_REG_RADIO_LO, P300_REG_FIREPLACE,
                                   P300_REG_BYPASS_TMAX, P300_REG_BYPASS_TMIN, P300_REG_STANDBY_H};
    uint8_t b[sizeof REGS + sizeof gw.prog];
    xSemaphoreTake(lock, portMAX_DELAY);
    *valid = gw.regs_valid && gw.prog_valid;
    for (size_t i = 0; i < sizeof REGS; i++)
        b[i] = gw.regs[REGS[i]];
    memcpy(b + sizeof REGS, gw.prog, sizeof gw.prog);
    xSemaphoreGive(lock);
    return crc16_ccitt(0xFFFF, b, sizeof b);
}

static bool gw_busy(void)
{
    int16_t st = gw_read_reg(P300_REG_STATE);
    return st == P300_ST_CAL_INITIAL || st == P300_ST_CAL_WEEKLY;
}

static int gw_cal_result(void)
{
    int16_t c = gw_read_reg(P300_REG_CAL_STATUS); /* 3 calibrated, 6 initial calibration failed */
    return c == 3 ? 1 : c == 6 ? 0 : -1;
}

static bool gw_weekly_calibration(int *wday, int *hour)
{
    *wday = 1; /* the original calibrates every Monday at 10:00 (firmware analysis) */
    *hour = 10;
    return true;
}

/* Write into the original mainboard (way back from the new board to an original one, or restoring a backup of the
 * original). Only settings the remote control writes itself: base flow (Reg 1), fireplace (13), bypass T max / T min
 * (14/15), standby hours (42), timer programs (512 ff.). Never Reg 12 / 47, no radio address, hours or calibration.
 * Source: the "original" registers of the backup, otherwise the AVR settings converted back. */
static bool write_wait(uint16_t a, const uint8_t *v, uint8_t n)
{
    for (int t = 0; t < 50; t++) { /* the write queue holds 4 requests: wait while it is full */
        if (gw_write_regs(a, v, n))
            return true;
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    return false;
}

static uint8_t clamp(double v, int lo, int hi) { return (uint8_t)(v < lo ? lo : v > hi ? hi : v); }

static const char *gw_restore(const cJSON *root, unsigned flags)
{
    (void)flags; /* the original mainboard has no calibration data of the AVR */
    if (!gw_online(&gw, now_ms()))
        return "the original mainboard does not answer";
    uint8_t r1, r13, r14, r15, r42, prog[P300_PROGRAMS * P300_PROG_SIZE];
    bool have_prog = false;
    const cJSON *orig = cJSON_GetObjectItemCaseSensitive(root, "original");
    const cJSON *avr = cJSON_GetObjectItemCaseSensitive(root, "avr");
    const cJSON *regs = cJSON_GetObjectItemCaseSensitive(orig, "regs");
    uint8_t img[P300_REGS];
    if (cJSON_IsString(regs) && hex_parse(regs->valuestring, img, sizeof img) == P300_REGS) {
        r1 = img[P300_REG_BASE_FLOW], r13 = img[P300_REG_FIREPLACE], r14 = img[P300_REG_BYPASS_TMAX];
        r15 = img[P300_REG_BYPASS_TMIN], r42 = img[P300_REG_STANDBY_H];
        const cJSON *p = cJSON_GetObjectItemCaseSensitive(orig, "programs");
        have_prog = cJSON_IsString(p) && hex_parse(p->valuestring, prog, sizeof prog) == (int)sizeof prog;
    } else if (cJSON_IsObject(avr)) {
        const cJSON *cfg = cJSON_GetObjectItemCaseSensitive(avr, "config");
        if (!cJSON_IsArray(cfg) || cJSON_GetArraySize(cfg) <= CFG_STANDBY_H)
            return "backup without AVR settings";
#define CFG(i) (cJSON_GetArrayItem(cfg, (i))->valuedouble)
        r1 = clamp(CFG(CFG_BASE_FLOW) / 10.0 + 0.5, 1, 255);
        r13 = clamp(CFG(CFG_FIREPLACE), 0, 4);
        r14 = clamp(CFG(CFG_BYPASS_TMAX) / 10.0 + 0.5, 20, 30); /* limits of the remote control */
        r15 = clamp(CFG(CFG_BYPASS_TMIN) / 10.0 + 0.5, 10, 20);
        r42 = clamp(CFG(CFG_STANDBY_H), 0, 24);
#undef CFG
        const cJSON *p = cJSON_GetObjectItemCaseSensitive(avr, "programs");
        have_prog = cJSON_IsString(p) && hex_parse(p->valuestring, prog, sizeof prog) == (int)sizeof prog;
    } else {
        return NULL; /* nothing for the unit in this backup */
    }
    bool ok = write_wait(P300_REG_BASE_FLOW, &r1, 1) && write_wait(P300_REG_FIREPLACE, &r13, 1) &&
              write_wait(P300_REG_BYPASS_TMAX, &r14, 1) && write_wait(P300_REG_BYPASS_TMIN, &r15, 1) &&
              write_wait(P300_REG_STANDBY_H, &r42, 1);
    for (int i = 0; ok && have_prog && i < P300_PROGRAMS; i++) /* one program (6 registers) per write, like the FB */
        ok = write_wait((uint16_t)(P300_PROG_BASE + i * P300_PROG_SIZE), prog + i * P300_PROG_SIZE, P300_PROG_SIZE);
    return ok ? NULL : "writing into the original mainboard failed";
}

static size_t gw_backup_json(char *buf, size_t max)
{
    /* raw image of the original (Reg 0-47, programs): imported into the AVR later with lib/p300_import.c */
    char regs[2 * P300_REGS + 1], prog[2 * sizeof gw.prog + 1];
    xSemaphoreTake(lock, portMAX_DELAY);
    bool rv = gw.regs_valid, pv = gw.prog_valid;
    if (rv)
        hex_str(regs, gw.regs, P300_REGS);
    if (pv)
        hex_str(prog, gw.prog, sizeof gw.prog);
    xSemaphoreGive(lock);
    if (!rv)
        return 0;
    int n = snprintf(buf, max, "\"original\":{\"regs\":\"%s\",\"programs\":%s%s%s}", regs, pv ? "\"" : "",
                     pv ? prog : "null", pv ? "\"" : "");
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

/* Reg 26 of the original -> fault codes of the new board */
static uint32_t gw_faults(void)
{
    /* Reg 23, message code of the remote control: 0x90 filter (confirmed), 0x50/0x51 fan fault (code 0x256E) */
    int16_t m = gw_read_reg(P300_REG_MESSAGE);
    uint32_t f = m == P300_MSG_FILTER ? FAULT_BIT(FAULT_FILTER) : m >= 0 && (m & 0xFE) == 0x50 ? FAULT_BIT(FAULT_FAN) : 0;
    switch (gw_read_reg(P300_REG_STATE)) {
    case P300_ST_LOCKED: return f | FAULT_BIT(FAULT_FAN);
    case P300_ST_CAL_FAILED: return f | FAULT_BIT(FAULT_PRESSURE_UNREACHABLE);
    case P300_ST_SUPPLY_COLD: return f | FAULT_BIT(FAULT_SUPPLY_COLD);
    default: return f;
    }
}

static size_t gw_setup_json(char *buf, size_t max)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    bool on = gw_online(&gw, now_ms()), rv = gw.regs_valid, pv = gw.prog_valid;
    xSemaphoreGive(lock);
    int n = snprintf(buf, max, "\"original_online\":%s,\"regs\":%s,\"programs\":%s", on ? "true" : "false",
                     rv ? "true" : "false", pv ? "true" : "false");
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

static const char *gw_setup_apply(const cJSON *o)
{
    (void)o;
    return "not available in gateway mode: the settings stay in the original mainboard";
}

static bool gw_co2_cmd(uint8_t cmd, uint16_t a, uint16_t b)
{
    (void)cmd, (void)a, (void)b;
    return false; /* no sensors in gateway mode */
}

/* Sensors of the original: T1-T4 (Reg 16-19), differential pressure in sensor counts (byte 0x3C/0x3D, about 1 Pa per
 * count; targets per calibration point at 0x30-0x37, Reg 22 = point), fan outputs 0x3A/0x3B (0-255 = 0-10 V) and the
 * speeds (Reg 33-36); notes modbus-register.md. */
static size_t gw_sensors_json(char *buf, size_t max)
{
    static const char *TN[4] = {"Außenluft T1", "Zuluft T2", "Abluft T3", "Fortluft T4"};
    uint8_t r[P300_REGS], x[24];
    xSemaphoreTake(lock, portMAX_DELAY);
    bool rv = gw.regs_valid && gw_online(&gw, now_ms());
    bool xv = gw.extra_valid && (uint32_t)(now_ms() - gw.extra_ms) < 3u * GW_EXTRA_POLL_MS;
    memcpy(r, gw.regs, sizeof r);
    memcpy(x, gw.extra, sizeof x);
    bool on = gw_online(&gw, now_ms());
    uint32_t cnt[3] = {gw.polls, gw.timeouts, gw.bad_frames};
    xSemaphoreGive(lock);
    sens_buf sb;
    sens_begin(&sb, buf, max);
    sens_add(&sb, "Verbindung zum Mainboard", on ? "ok" : "fault",
             !gw_test ? "Modbus-Anfragen / Zeitüberschreitungen / fehlerhafte Frames / Bytes"
                      : (gw_test_ack ? "Gateway-Test, der AVR spielt das Mainboard; Anfragen / Zeitüberschreitungen / fehlerhafte Frames / Bytes"
                                     : "Gateway-Test, der AVR hat nicht bestätigt; Anfragen / Zeitüberschreitungen / fehlerhafte Frames / Bytes"),
             "%lu / %lu / %lu / %lu", (unsigned long)cnt[0], (unsigned long)cnt[1], (unsigned long)cnt[2],
             (unsigned long)mb_bytes);
    for (int i = 0; i < 4; i++) {
        uint8_t t = r[P300_REG_T1 + i];
        if (!rv)
            sens_add(&sb, TN[i], "wait", "keine Antwort vom Mainboard", "–");
        else if (t == 0x80)
            sens_add(&sb, TN[i], "fault", "Fühler offen oder kurzgeschlossen", "–");
        else
            sens_add(&sb, TN[i], "ok", "NTC am Original-Mainboard", "%d °C", (int8_t)t);
    }
    sens_add_heat_recovery(&sb); /* whole degrees here: rough */
    static const char *PN[2] = {"Drucksensor 1 (Abluft)", "Drucksensor 2 (Zuluft)"};
    uint8_t pt = r[P300_REG_CAL_POINT] & 3u;
    /* Gateway test: the AVR does not emulate the RAM image of the original (0x30-0x47 read as 0), the pressures would
     * always show 0 counts (user 11.12.2026: leave them out) */
    for (int i = 0; i < 2 && !gw_test; i++) {
        if (!xv) {
            sens_add(&sb, PN[i], "wait", "noch nicht gelesen", "–");
            continue;
        }
        char info[64];
        snprintf(info, sizeof info, "Ziel %u Counts (%s Punkt), Lüfterausgang %u %%", x[i * 4 + pt],
                 pt < 2 ? "oberer" : "unterer", (x[0x0A + i] * 100u + 127u) / 255u);
        /* the info text is built from numbers only: no escaping needed */
        sens_add(&sb, PN[i], "ok", info, "%u Counts", x[0x0C + i]);
    }
    static const char *FN[2] = {"Tacho Abluftventilator", "Tacho Zuluftventilator"};
    for (int i = 0; i < 2; i++) {
        unsigned rpm = (unsigned)(r[P300_REG_RPM1 + 2 * i] << 8 | r[P300_REG_RPM1 + 2 * i + 1]);
        if (!rv)
            sens_add(&sb, FN[i], "wait", "", "–");
        else
            sens_add(&sb, FN[i], "ok", "", "%u U/min (%u.%u Hz)", rpm, rpm / 60u, (rpm % 60u) / 6u);
    }
    /* further registers of the original (meaning from the code analysis 13.12.2026, J8 not measured on a unit) */
    if (rv) {
        /* Reg 30 low 7 bits: source of the level (original Task 5, 0x1994-0x1A92) */
        uint8_t src = r[P300_REG_BYPASS_PROG] & 0x7Fu;
        const char *sn = src == 0x7F ? "Hand / Fernbedienung" : src == 0x32 ? "Zeitprogramm" : src == 0x28 ? "J8 Pin 2 (Stufe 1)"
                         : src == 0x0A ? "J8 Pin 4 (Stufe 3)" : src == 0x1E ? "J8 Pin 7 (0–10 V)" : NULL;
        if (sn)
            sens_add(&sb, "Stufe vorgegeben von", "ok", "Reg 30 des Originals", "%s", sn);
        else
            sens_add(&sb, "Stufe vorgegeben von", "ok", "Reg 30 des Originals, Code unbekannt", "0x%02X", src);
        /* Reg 24 = step counter 0-10 of the pre-heater (0x0691), output n/10 on J8 pin 5 */
        uint8_t h = r[P300_REG_HEATER_V];
        if (h)
            sens_add(&sb, "Vorheizregister", "ok", "Reg 24: Stufe 0–10, Ausgang J8 Pin 5", "Stufe %u (%u %%)", h, h * 10u);
        else
            sens_add(&sb, "Vorheizregister", "ok", "Reg 24: frei bei T1 unter 0 °C", "aus");
        uint8_t m = r[P300_REG_MESSAGE];
        if (m)
            sens_add(&sb, "Meldung des Originals", "fault",
                     m == P300_MSG_FILTER ? "Reg 23: Filter" : (m & 0xFEu) == 0x50 ? "Reg 23: Lüfterfehler"
                                                                                   : "Reg 23: Bedeutung offen",
                     "0x%02X", m);
        unsigned cd = (unsigned)(r[P300_REG_COUNTDOWN] << 8 | r[P300_REG_COUNTDOWN + 1]);
        if (cd)
            sens_add(&sb, "Countdown", "ok", "Reg 38/39, z. B. bis zur Kalibrierung nach dem Einschalten", "%u s", cd);
    }
    if (xv && !gw_test) {
        /* Reg 67/68: J8 pin 2 / pin 4 as read by the original (P0.6 / P2.7, active low), Reg 69: pin 7 ADC 0-255 with
         * the thresholds 60 / 120 / 180 for level 1 / 2 / 3 (original 0x1DE8-0x1E4F) */
        static const char *JN[2] = {"J8 Pin 2 (Stufe 1)", "J8 Pin 4 (Stufe 3)"};
        for (int i = 0; i < 2; i++) {
            uint8_t v = x[67 - GW_EXTRA_FIRST + i];
            sens_add(&sb, JN[i], "ok", "Reg 67/68 des Originals, aktiv bei 0 (aus dem Code, nicht gemessen)", "%s",
                     v ? "offen" : "geschlossen");
        }
        uint8_t a = x[69 - GW_EXTRA_FIRST];
        sens_add(&sb, "J8 Pin 7 (0–10 V)", "ok", "Reg 69 des Originals: ADC-Rohwert, ab 60/120/180 Stufe 1/2/3", "%u → %s", a,
                 a < 60 ? "keine Vorgabe" : a < 120 ? "Stufe 1" : a < 180 ? "Stufe 2" : "Stufe 3");
    }
    size_t n = sens_end(&sb);
    if (!n || n + 40 >= max)
        return 0;
    n += (size_t)snprintf(buf + n, max - n, ",\"fan_test\":null");
    return n;
}

static const char *gw_fan_test(bool enable, uint8_t ex, uint8_t sup)
{
    (void)enable, (void)ex, (void)sup;
    return "fan test only with the new mainboard";
}

static const char *gw_bypass_mode(uint8_t mode)
{
    (void)mode;
    return "only with the new mainboard";
}

static const char *gw_beep(uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
    (void)count, (void)on_ms, (void)off_ms;
    return "only with the new mainboard";
}

/* Installer page in gateway mode (user 11.12.2026): only what the original holds in its registers, in the units of
 * the new board (CFG_*). Writable only the registers the remote control writes too (modbus.md: Reg 1, 13, 14, 15,
 * 42); variant (writing resets the original), radio address and reference speeds are shown read only. */
typedef struct {
    uint8_t id, reg, mul; /* CFG id, register, CFG value = register x mul */
    bool rw;
    int16_t lo, hi;       /* range of the original (remote control menu), as on the AVR (settings.c) */
    int16_t flo, fhi;     /* accepted when writing: the wider range of the AVR (e.g. T min 5 degC was found on a unit) */
} gw_param;
static const gw_param GWP[] = {
    {CFG_VARIANT, P300_REG_VARIANT, 1, false, 0, 0, 0, 0},
    {CFG_BASE_FLOW, P300_REG_BASE_FLOW, 10, true, 80, 350, 80, 350},
    {CFG_BYPASS_TMAX, P300_REG_BYPASS_TMAX, 10, true, 200, 300, 150, 350},
    {CFG_BYPASS_TMIN, P300_REG_BYPASS_TMIN, 10, true, 100, 200, 50, 250},
    {CFG_FIREPLACE, P300_REG_FIREPLACE, 1, true, 0, 4, 0, 4},
    {CFG_STANDBY_H, P300_REG_STANDBY_H, 1, true, 0, 24, 0, 24},
    {CFG_RADIO_ADDR, P300_REG_RADIO_HI, 0, false, 0, 0, 0, 0},
    {CFG_FALLBACK_RPM_EXHAUST, P300_REG_REF1, 14, false, 0, 0, 0, 0},
    {CFG_FALLBACK_RPM_SUPPLY, P300_REG_REF2, 14, false, 0, 0, 0, 0},
};

static size_t gw_params_json(char *buf, size_t max)
{
    uint8_t r[P300_REGS];
    xSemaphoreTake(lock, portMAX_DELAY);
    bool ok = gw.regs_valid && gw_online(&gw, now_ms());
    memcpy(r, gw.regs, sizeof r);
    xSemaphoreGive(lock);
    if (!ok)
        return 0;
    size_t o = (size_t)snprintf(buf, max, "\"gateway\":true,\"defaults\":false,\"total\":%u,\"params\":[",
                                (unsigned)(sizeof GWP / sizeof GWP[0]));
    for (size_t i = 0; i < sizeof GWP / sizeof GWP[0] && o < max; i++) {
        const gw_param *p = &GWP[i];
        int32_t v = p->mul ? (int32_t)r[p->reg] * p->mul : (int32_t)(r[p->reg] << 8 | r[p->reg + 1]);
        if (p->id == CFG_VARIANT)
            v = r[p->reg] == 2 ? 1 : 0;
        if (p->rw)
            o += (size_t)snprintf(buf + o, max - o, "%s[%u,%ld,null,%d,%d,%d,%d]", i ? "," : "", p->id, (long)v, p->lo,
                                  p->hi, p->flo, p->fhi);
        else
            o += (size_t)snprintf(buf + o, max - o, "%s[%u,%ld]", i ? "," : "", p->id, (long)v);
    }
    if (o + 2 >= max)
        return 0;
    o += (size_t)snprintf(buf + o, max - o, "]");
    return o;
}

static const char *gw_param_set(uint8_t id, int32_t v, bool force)
{
    for (size_t i = 0; i < sizeof GWP / sizeof GWP[0]; i++) {
        const gw_param *p = &GWP[i];
        if (p->id != id)
            continue;
        if (!p->rw)
            return "read only on the original mainboard";
        if (v < (force ? p->flo : p->lo) || v > (force ? p->fhi : p->hi) || v % p->mul)
            return "out of range";
        uint8_t b = (uint8_t)(v / p->mul);
        return write_wait(p->reg, &b, 1) ? NULL : "the mainboard did not confirm";
    }
    return "not available in gateway mode";
}

const device_ops GATEWAY_OPS = {
    "gateway", gw_start, gw_get_status, gw_set_level, gw_read_reg, gw_write_regs, gw_backup_json, gw_settings_crc,
    gw_busy, gw_cal_result, gw_weekly_calibration, gw_restore, gw_avr_fw_json, gw_faults, gw_setup_json, gw_setup_apply,
    gw_co2_cmd, gw_sensors_json, gw_fan_test, gw_bypass_mode, gw_beep, NULL, NULL, NULL, NULL, /* no sensor nodes */
    gw_params_json, gw_param_set,
};
