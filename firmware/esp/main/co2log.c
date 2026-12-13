/* CO2 calibration history in the storage partition, see co2log.h */
#include "co2log.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

#include "crc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

static const char *TAG = "co2log";
#define PATH "/store/co2.bin"

typedef struct __attribute__((packed)) {
    uint32_t seq;
    uint16_t day, min, decay, baseline;
    int16_t offset;
    uint8_t src, stored;
    uint8_t serial[6];
    uint16_t crc;
} day_rec;  /* 26 bytes */
typedef struct __attribute__((packed)) {
    uint32_t seq;
    uint16_t week;      /* (day + 3) / 7: weeks starting on Monday */
    uint8_t n;          /* days */
    uint16_t min_lo, min_hi; /* lowest / highest daily minimum */
    uint16_t baseline;  /* last baseline of the week */
    int16_t offset;     /* last offset of the week */
    uint16_t crc;
} week_rec; /* 17 bytes */
typedef struct __attribute__((packed)) {
    uint32_t seq;
    uint32_t time;      /* seconds since 1970 (UTC, XIAO clock), 0 = unknown */
    uint8_t code, port;
    int16_t value;
    uint16_t ref, day;
    uint8_t serial[6];
    uint16_t crc;
} event_rec; /* 24 bytes */

typedef struct {
    const char *name;
    uint32_t base;  /* file offset */
    uint16_t size, count;
    uint16_t head;  /* next slot */
    uint32_t seq;   /* last sequence number, 0 = empty */
} ring;

static ring rings[3] = {
    {"days", 0, sizeof(day_rec), CO2LOG_DAYS, 0, 0},
    {"weeks", CO2LOG_DAYS * sizeof(day_rec), sizeof(week_rec), CO2LOG_WEEKS, 0, 0},
    {"events", CO2LOG_DAYS * sizeof(day_rec) + CO2LOG_WEEKS * sizeof(week_rec), sizeof(event_rec), CO2LOG_EVENTS, 0, 0},
};
#define FILE_SIZE (CO2LOG_DAYS * sizeof(day_rec) + CO2LOG_WEEKS * sizeof(week_rec) + CO2LOG_EVENTS * sizeof(event_rec))
static SemaphoreHandle_t lock;
static bool ok;
static week_rec cur_week; /* newest week record (seq 0 = none) */

static bool rec_valid(const uint8_t *r, uint16_t size)
{
    uint32_t seq;
    memcpy(&seq, r, 4);
    uint16_t c;
    memcpy(&c, r + size - 2, 2);
    return seq != 0 && seq != 0xFFFFFFFFu && c == crc16_ccitt(0xFFFF, r, size - 2u);
}

static void scan(FILE *f, ring *g, void *newest)
{
    uint8_t r[32];
    g->seq = 0;
    g->head = 0;
    for (uint16_t i = 0; i < g->count; i++) {
        if (fseek(f, (long)(g->base + (uint32_t)i * g->size), SEEK_SET) || fread(r, g->size, 1, f) != 1)
            break;
        if (!rec_valid(r, g->size))
            continue;
        uint32_t seq;
        memcpy(&seq, r, 4);
        if (seq > g->seq) {
            g->seq = seq;
            g->head = (uint16_t)((i + 1u) % g->count);
            if (newest)
                memcpy(newest, r, g->size);
        }
    }
}

void co2log_init(void)
{
    lock = xSemaphoreCreateMutex();
    FILE *f = fopen(PATH, "rb");
    if (!f) { /* create with the full size, so later writes never run out of space */
        f = fopen(PATH, "wb");
        if (!f) {
            ESP_LOGE(TAG, "cannot create %s", PATH);
            return;
        }
        static const uint8_t ff[64] = {[0 ... 63] = 0xFF};
        for (size_t o = 0; o < FILE_SIZE; o += sizeof ff)
            fwrite(ff, 1, FILE_SIZE - o < sizeof ff ? FILE_SIZE - o : sizeof ff, f);
        fclose(f);
        f = fopen(PATH, "rb");
        if (!f)
            return;
    }
    scan(f, &rings[0], NULL);
    scan(f, &rings[1], &cur_week);
    scan(f, &rings[2], NULL);
    fclose(f);
    if (!rings[1].seq)
        memset(&cur_week, 0, sizeof cur_week);
    ok = true;
    ESP_LOGI(TAG, "%lu days, %lu weeks, %lu events", (unsigned long)rings[0].seq, (unsigned long)rings[1].seq,
             (unsigned long)rings[2].seq);
}

/* writes rec into slot (or the next slot if slot < 0) of ring g; sets seq and CRC */
static void put(ring *g, void *rec, int slot)
{
    uint8_t *r = rec;
    uint32_t seq = slot < 0 ? g->seq + 1u : 0;
    if (slot < 0) {
        slot = g->head;
        g->head = (uint16_t)((g->head + 1u) % g->count);
        g->seq = seq;
    } else {
        memcpy(&seq, r, 4); /* in place: keep the sequence number */
    }
    memcpy(r, &seq, 4);
    uint16_t c = crc16_ccitt(0xFFFF, r, g->size - 2u);
    memcpy(r + g->size - 2, &c, 2);
    FILE *f = fopen(PATH, "r+b");
    if (!f)
        return;
    if (!fseek(f, (long)(g->base + (uint32_t)slot * g->size), SEEK_SET))
        fwrite(r, g->size, 1, f);
    fclose(f);
}

static uint16_t local_day(void)
{
    time_t t = time(NULL);
    if (t < 1700000000) /* clock not set */
        return 0;
    struct tm lt;
    localtime_r(&t, &lt);
    int y = lt.tm_year + 1900, m = lt.tm_mon + 1; /* days since 1970 of the local date (Howard Hinnant) */
    y -= m <= 2;
    int era = y / 400, yoe = y - era * 400;
    int doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + lt.tm_mday - 1;
    return (uint16_t)(era * 146097 + yoe * 365 + yoe / 4 - yoe / 100 + doy - 719468);
}

void co2log_day(const msg_co2_day *d)
{
    if (!ok)
        return;
    xSemaphoreTake(lock, portMAX_DELAY);
    day_rec r = {0};
    r.day = d->day ? d->day : local_day();
    r.min = d->min_ppm;
    r.decay = d->decay_ppm;
    r.baseline = d->baseline;
    r.offset = d->offset;
    r.src = d->baseline_src;
    r.stored = d->stored;
    memcpy(r.serial, d->serial, 6);
    put(&rings[0], &r, -1);
    if (r.day && r.stored) {
        uint16_t wk = (uint16_t)((r.day + 3u) / 7u);
        int slot = -1;
        if (cur_week.seq && cur_week.week == wk) {
            slot = (rings[1].head + CO2LOG_WEEKS - 1) % CO2LOG_WEEKS; /* the newest record */
            cur_week.n++;
            if (r.min < cur_week.min_lo)
                cur_week.min_lo = r.min;
            if (r.min > cur_week.min_hi)
                cur_week.min_hi = r.min;
        } else {
            memset(&cur_week, 0, sizeof cur_week);
            cur_week.week = wk;
            cur_week.n = 1;
            cur_week.min_lo = cur_week.min_hi = r.min;
        }
        cur_week.baseline = r.baseline;
        cur_week.offset = r.offset;
        put(&rings[1], &cur_week, slot);
    }
    xSemaphoreGive(lock);
}

void co2log_event(const msg_co2_event *e)
{
    if (!ok)
        return;
    xSemaphoreTake(lock, portMAX_DELAY);
    event_rec r = {0};
    time_t t = time(NULL);
    r.time = t >= 1700000000 ? (uint32_t)t : 0;
    r.code = e->code;
    r.port = e->port;
    r.value = e->value;
    r.ref = e->ref_ppm;
    r.day = e->day;
    memcpy(r.serial, e->serial, 6);
    put(&rings[2], &r, -1);
    xSemaphoreGive(lock);
}

static void serial_hex(char *o, const uint8_t *s)
{
    for (int i = 0; i < 6; i++)
        sprintf(o + 2 * i, "%02x", s[i]);
}

/* oldest to newest */
bool co2log_json(bool (*out)(void *ctx, const char *s, size_t n), void *ctx)
{
    if (!ok)
        return out(ctx, "{\"days\":[],\"weeks\":[],\"events\":[]}", 34);
    xSemaphoreTake(lock, portMAX_DELAY);
    FILE *f = fopen(PATH, "rb");
    bool good = f != NULL;
    char line[112];
    uint8_t r[32];
    for (int k = 0; k < 3 && good; k++) {
        ring *g = &rings[k];
        int n = snprintf(line, sizeof line, "%s\"%s\":[", k ? "]," : "{", g->name);
        good = out(ctx, line, (size_t)n);
        bool first = true;
        uint16_t valid = g->seq < g->count ? (uint16_t)g->seq : g->count;
        for (uint16_t i = 0; good && i < valid; i++) {
            uint16_t slot = (uint16_t)((g->head + g->count - valid + i) % g->count);
            if (fseek(f, (long)(g->base + (uint32_t)slot * g->size), SEEK_SET) || fread(r, g->size, 1, f) != 1)
                break;
            if (!rec_valid(r, g->size))
                continue;
            char sn[13];
            if (k == 0) {
                day_rec d;
                memcpy(&d, r, sizeof d);
                serial_hex(sn, d.serial);
                n = snprintf(line, sizeof line, "%s[%u,%u,%u,%u,%d,%u,%u,\"%s\"]", first ? "" : ",", d.day, d.min,
                             d.decay, d.baseline, d.offset, d.src, d.stored, sn);
            } else if (k == 1) {
                week_rec w;
                memcpy(&w, r, sizeof w);
                n = snprintf(line, sizeof line, "%s[%u,%u,%u,%u,%u,%d]", first ? "" : ",", w.week, w.n, w.min_lo,
                             w.min_hi, w.baseline, w.offset);
            } else {
                event_rec e;
                memcpy(&e, r, sizeof e);
                serial_hex(sn, e.serial);
                n = snprintf(line, sizeof line, "%s[%lu,%u,%u,%d,%u,%u,\"%s\"]", first ? "" : ",",
                             (unsigned long)e.time, e.code, e.port, e.value, e.ref, e.day, sn);
            }
            first = false;
            good = out(ctx, line, (size_t)n);
        }
    }
    if (f)
        fclose(f);
    xSemaphoreGive(lock);
    /* field order of the arrays */
    static const char tail[] =
        "],\"format\":{\"days\":[\"day\",\"min\",\"decay\",\"baseline\",\"offset\",\"source\",\"stored\",\"serial\"],"
        "\"weeks\":[\"week\",\"days\",\"min_lo\",\"min_hi\",\"baseline\",\"offset\"],"
        "\"events\":[\"time\",\"code\",\"port\",\"value\",\"ref\",\"day\",\"serial\"]}}";
    return good && out(ctx, tail, sizeof tail - 1u);
}
