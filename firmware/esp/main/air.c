#include "air.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "device.h"
#include "driver/temperature_sensor.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "protocol.h"

static const char *TAG = "air";

/* 24 h in hourly buckets: sums of SHT45 - NTC per place (0.1 K) and of the heat balance residual with NTC (0) and
 * with SHT45 (1), only while the fans run and T3 - T1 >= 8 K (as the heat recovery, device.h) */
#define BUCKETS 24
typedef struct {
    int32_t d_sum[4];
    uint16_t d_n[4];
    int32_t b_sum[2];
    uint16_t b_n[2];
} bucket;
static bucket ring[BUCKETS];
static uint8_t cur_b;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static temperature_sensor_handle_t tsens;
static volatile int16_t esp_c10 = DEV_T_UNKNOWN;

/* port of a place (first port with a sensor there), -1 none */
static int place_port(int32_t map, int place)
{
    for (int p = 0; p < NODE_PORTS; p++)
        if (SMAP_LOC(map, p) == place && device_node_kinds((uint8_t)p) > 0)
            return p;
    return -1;
}

static bool place_sht(int32_t map, int place, node_sht45 *v)
{
    int p = place_port(map, place);
    return p >= 0 && device_node_read((uint8_t)p, NODE_SHT45, v, sizeof *v);
}

/* (T2 - T1) - (T3 - T4) * Q_exhaust / Q_supply in 0.1 K: 0 if the four sensors agree with the heat balance */
static bool balance(const int16_t t[4], const device_status *s, int32_t *r)
{
    for (int i = 0; i < 4; i++)
        if (t[i] == DEV_T_UNKNOWN)
            return false;
    if (!s->flow_exhaust || !s->flow_supply || t[2] - t[0] < 80)
        return false;
    *r = (t[1] - t[0]) - (int32_t)(t[2] - t[3]) * s->flow_exhaust / s->flow_supply;
    return true;
}

static void sample(void)
{
    device_status s;
    int32_t map, view;
    if (!device_get_status(&s) || !s.online || !device_sensor_map(&map, &view))
        return;
    int16_t sht[4];
    bool all = true;
    int32_t d[4];
    bool dv[4];
    for (int i = 0; i < 4; i++) {
        node_sht45 v;
        dv[i] = false;
        sht[i] = DEV_T_UNKNOWN;
        if (place_sht(map, i + 1, &v)) {
            sht[i] = (int16_t)(v.t / 10);
            if (s.t_ntc_c10[i] != DEV_T_UNKNOWN) {
                d[i] = sht[i] - s.t_ntc_c10[i];
                dv[i] = true;
            }
        } else {
            all = false;
        }
    }
    int32_t r[2];
    bool rv[2] = {balance(s.t_ntc_c10, &s, &r[0]), all && balance(sht, &s, &r[1])};
    portENTER_CRITICAL(&mux);
    bucket *b = &ring[cur_b];
    for (int i = 0; i < 4; i++)
        if (dv[i] && b->d_n[i] < 0xFFFF) {
            b->d_sum[i] += d[i];
            b->d_n[i]++;
        }
    for (int k = 0; k < 2; k++)
        if (rv[k] && b->b_n[k] < 0xFFFF) {
            b->b_sum[k] += r[k];
            b->b_n[k]++;
        }
    portEXIT_CRITICAL(&mux);
}

static void air_task(void *arg)
{
    int64_t hour_start = esp_timer_get_time();
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(10000));
        if (esp_timer_get_time() - hour_start >= 3600LL * 1000000) {
            hour_start = esp_timer_get_time();
            portENTER_CRITICAL(&mux);
            cur_b = (uint8_t)((cur_b + 1) % BUCKETS);
            memset(&ring[cur_b], 0, sizeof ring[cur_b]);
            portEXIT_CRITICAL(&mux);
        }
        sample();
        float c;
        if (tsens && temperature_sensor_get_celsius(tsens, &c) == ESP_OK)
            esp_c10 = (int16_t)(c * 10.0f + (c < 0 ? -0.5f : 0.5f));
    }
}

void air_start(void)
{
    temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&cfg, &tsens) != ESP_OK || temperature_sensor_enable(tsens) != ESP_OK) {
        ESP_LOGW(TAG, "no die temperature");
        tsens = NULL;
    }
    xTaskCreate(air_task, "air", 3072, NULL, 2, NULL);
}

/* ---------------------------------------------------------------- JSON */
static int num(char *b, size_t m, int32_t v_c10, bool ok) /* 0.1 units as decimal or null */
{
    if (!ok)
        return snprintf(b, m, "null");
    return snprintf(b, m, "%s%ld.%ld", v_c10 < 0 ? "-" : "", (long)(labs(v_c10) / 10), (long)(labs(v_c10) % 10));
}

#define PUT(...)                                                                                                    \
    do {                                                                                                            \
        int n_ = snprintf(buf + o, max - o, __VA_ARGS__);                                                           \
        if (n_ < 0 || (size_t)n_ >= max - o)                                                                        \
            return 0;                                                                                               \
        o += (size_t)n_;                                                                                            \
    } while (0)
#define PUTNUM(v, ok)                                                                                               \
    do {                                                                                                            \
        int n_ = num(buf + o, max - o, (v), (ok));                                                                  \
        if (n_ < 0 || (size_t)n_ >= max - o)                                                                        \
            return 0;                                                                                               \
        o += (size_t)n_;                                                                                            \
    } while (0)

size_t air_json(char *buf, size_t max)
{
    device_status s;
    int32_t map = 0, view = 0;
    bool st = device_get_status(&s);
    bool hm = device_sensor_map(&map, &view);
    bucket sum = {0};
    portENTER_CRITICAL(&mux);
    for (int k = 0; k < BUCKETS; k++) {
        for (int i = 0; i < 4; i++) {
            sum.d_sum[i] += ring[k].d_sum[i];
            sum.d_n[i] = (uint16_t)(sum.d_n[i] + ring[k].d_n[i] > 0xFFFF ? 0xFFFF : sum.d_n[i] + ring[k].d_n[i]);
        }
        for (int i = 0; i < 2; i++) {
            sum.b_sum[i] += ring[k].b_sum[i];
            sum.b_n[i] = (uint16_t)(sum.b_n[i] + ring[k].b_n[i] > 0xFFFF ? 0xFFFF : sum.b_n[i] + ring[k].b_n[i]);
        }
    }
    portEXIT_CRITICAL(&mux);
    size_t o = 0;
    int co2_port = device_co2_port();
    PUT("{\"map\":%s,\"view\":%ld,\"sensor_map\":%ld,\"ports\":[", hm ? "true" : "false", (long)view, (long)map);
    for (int p = 0; p < NODE_PORTS; p++)
        PUT("%s%d", p ? "," : "", device_node_kinds((uint8_t)p));
    PUT("],\"places\":[");
    for (int i = 0; i < 4; i++) {
        int port = hm ? place_port(map, i + 1) : -1;
        PUT("%s{\"port\":%d,\"src\":\"%s\",\"t\":", i ? "," : "", port, (map & SMAP_SHT_BIT(i)) ? "sht" : "ntc");
        PUTNUM(s.t_c10[i], st && s.t_c10[i] != DEV_T_UNKNOWN);
        PUT(",\"ntc\":");
        PUTNUM(s.t_ntc_c10[i], st && s.t_ntc_c10[i] != DEV_T_UNKNOWN);
        node_sht45 h;
        bool hv = port >= 0 && device_node_read((uint8_t)port, NODE_SHT45, &h, sizeof h);
        PUT(",\"sht\":");
        PUTNUM(hv ? h.t / 10 : 0, hv);
        PUT(",\"rh\":");
        PUTNUM(hv ? h.rh / 10 : 0, hv);
        node_scd41 c;
        bool cv = port >= 0 && port == co2_port && st && s.co2_valid;
        uint16_t ppm = cv ? s.co2_ppm : 0;
        if (!cv && port >= 0 && device_node_read((uint8_t)port, NODE_SCD41, &c, sizeof c)) {
            cv = true;
            ppm = c.co2;
        }
        if (cv)
            PUT(",\"co2\":%u", ppm);
        node_sgp41 g;
        if (port >= 0 && device_node_read((uint8_t)port, NODE_SGP41, &g, sizeof g))
        {
            PUT(",\"voc_raw\":%u,\"nox_raw\":%u,\"sgp_wait\":%s", g.sraw_voc, g.sraw_nox, g.conditioning ? "true" : "false");
            if (g.voc_index) /* gas index, 0 = not yet */
                PUT(",\"voc\":%u", g.voc_index);
            if (g.nox_index)
                PUT(",\"nox\":%u", g.nox_index);
        }
        node_sps30 pm;
        if (port >= 0 && device_node_read((uint8_t)port, NODE_SPS30, &pm, sizeof pm))
            PUT(",\"pm25\":%u.%u", pm.mc_pm25 / 10u, pm.mc_pm25 % 10u);
        PUT(",\"d24\":");
        PUTNUM(sum.d_n[i] ? sum.d_sum[i] / sum.d_n[i] : 0, sum.d_n[i] > 0);
        PUT(",\"d24_n\":%u}", sum.d_n[i]);
    }
    PUT("],\"balance\":{\"ntc\":");
    PUTNUM(sum.b_n[0] ? sum.b_sum[0] / sum.b_n[0] : 0, sum.b_n[0] > 0);
    PUT(",\"sht\":");
    PUTNUM(sum.b_n[1] ? sum.b_sum[1] / sum.b_n[1] : 0, sum.b_n[1] > 0);
    PUT(",\"n_ntc\":%u,\"n_sht\":%u},\"mcu\":{\"esp\":", sum.b_n[0], sum.b_n[1]);
    int16_t e = esp_c10;
    PUTNUM(e, e != DEV_T_UNKNOWN);
    PUT(",\"avr\":");
    PUTNUM(s.mcu_avr_c10, st && s.mcu_avr_c10 != DEV_T_UNKNOWN);
    PUT(",\"esp_heap\":%lu,\"esp_heap_min\":%lu", (unsigned long)esp_get_free_heap_size(),
        (unsigned long)esp_get_minimum_free_heap_size());
    if (st && s.ram_avr_free)
        PUT(",\"avr_ram_free\":%u", s.ram_avr_free);
    PUT(",\"esp_uptime\":%lu", (unsigned long)(esp_timer_get_time() / 1000000));
    if (st && s.avr_uptime_s)
        PUT(",\"avr_uptime\":%lu", (unsigned long)s.avr_uptime_s);
    PUT("}}");
    return o;
}
