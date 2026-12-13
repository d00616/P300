#include "maint.h"

#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "device.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "json_util.h"
#include "nvs.h"
#include "sdkconfig.h"
#include "store.h"

typedef struct {
    char id[16];
    char name[MAINT_NAME];
    uint32_t interval_h; /* 0 = not set */
    uint32_t last_h;     /* operating hours at the last reset; 0xFFFFFFFF = never reset (counts from first enable) */
    uint8_t enabled;
    uint8_t custom;      /* room filter added by the user */
} item;

typedef struct {
    uint8_t asked;
    uint8_t n;
    item it[MAINT_MAX];
} maint_store;

static maint_store ms;
static SemaphoreHandle_t lock;

/* built-in items; intervals: original service countdown 9 000 h (Reg 40/41), fan bearings 40 000 h (ebm-papst
 * manual K3G190-RC05-03, grease life); 0 = no source for an interval, the user sets it */
static const struct {
    const char *id, *name;
    uint32_t interval_h;
} BUILTIN[] = {
    {"filter_supply", "Gerätefilter Außenluft", 9000},
    {"filter_extract", "Gerätefilter Abluft", 9000},
    {"intake", "Ansauggitter/-filter außen", 9000},
    {"heat_exchanger", "Wärmetauscher reinigen", 9000},
    {"fans", "Laufräder reinigen", 9000},
    {"condensate", "Kondensatablauf und Siphon", 9000},
    {"temp_sensors", "Lage der Temperaturfühler", 9000},
    {"pressure_sensors", "Drucksensoren prüfen", 9000},
    {"ducts", "Kanalnetz prüfen", 0},
    {"bearings", "Ventilatorlager", 40000},
};
#define N_BUILTIN (sizeof BUILTIN / sizeof BUILTIN[0])

static void save(void)
{
    nvs_handle_t h;
    if (nvs_open("maint", NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_blob(h, "items", &ms, sizeof ms);
    nvs_commit(h);
    nvs_close(h);
    store_settings_changed(); /* new backup version */
}

void maint_init(void)
{
    lock = xSemaphoreCreateMutex();
    nvs_handle_t h;
    size_t len = sizeof ms;
    memset(&ms, 0, sizeof ms);
    bool ok = false;
    if (nvs_open("maint", NVS_READONLY, &h) == ESP_OK) {
        ok = nvs_get_blob(h, "items", &ms, &len) == ESP_OK && len == sizeof ms;
        nvs_close(h);
    }
    if (!ok)
        memset(&ms, 0, sizeof ms);
    for (size_t i = 0; i < N_BUILTIN; i++) { /* add built-in items missing after a firmware update */
        bool found = false;
        for (int k = 0; k < ms.n; k++)
            if (!strcmp(ms.it[k].id, BUILTIN[i].id)) {
                found = true;
                if (!ms.it[k].custom) /* names of built-in items cannot be edited: take the current (German) one */
                    snprintf(ms.it[k].name, sizeof ms.it[k].name, "%s", BUILTIN[i].name);
            }
        if (!found && ms.n < MAINT_MAX) {
            item *t = &ms.it[ms.n++];
            memset(t, 0, sizeof *t);
            snprintf(t->id, sizeof t->id, "%s", BUILTIN[i].id);
            snprintf(t->name, sizeof t->name, "%s", BUILTIN[i].name);
            t->interval_h = BUILTIN[i].interval_h;
            t->last_h = 0xFFFFFFFFu;
        }
    }
}

static uint32_t hours_now(bool *ok)
{
    device_status s;
    *ok = device_get_status(&s) && s.hours;
    return s.hours;
}

void maint_shift_hours(int64_t d)
{
    xSemaphoreTake(lock, portMAX_DELAY);
    for (int i = 0; i < ms.n; i++) {
        item *t = &ms.it[i];
        if (t->last_h == 0xFFFFFFFFu)
            continue;
        int64_t v = (int64_t)t->last_h + d;
        t->last_h = v < 0 ? 0 : v >= 0xFFFFFFFF ? 0xFFFFFFFEu : (uint32_t)v;
    }
    save();
    xSemaphoreGive(lock);
}

static item *find(const char *id)
{
    for (int i = 0; i < ms.n; i++)
        if (!strcmp(ms.it[i].id, id))
            return &ms.it[i];
    return NULL;
}

/* due in hours (negative = overdue); false if not running */
static bool due_in(const item *t, uint32_t now, bool hours_ok, long *d)
{
    if (!t->enabled || !t->interval_h || !hours_ok || t->last_h == 0xFFFFFFFFu)
        return false;
    *d = (long)t->interval_h - (long)(now - t->last_h);
    return true;
}

static size_t list(char *buf, size_t max, bool state)
{
    bool ok;
    uint32_t now = state ? hours_now(&ok) : 0;
    if (!state)
        ok = false;
    size_t o = (size_t)snprintf(buf, max, "[");
    xSemaphoreTake(lock, portMAX_DELAY);
    for (int i = 0; i < ms.n && o < max; i++) {
        const item *t = &ms.it[i];
        char name[80];
        json_esc(name, sizeof name, t->name);
        o += (size_t)snprintf(buf + o, max - o, "%s{\"id\":\"%s\",\"name\":\"%s\",\"enabled\":%s,\"interval_h\":%lu,\"custom\":%s",
                              i ? "," : "", t->id, name, t->enabled ? "true" : "false", (unsigned long)t->interval_h,
                              t->custom ? "true" : "false");
        if (o < max && t->last_h != 0xFFFFFFFFu)
            o += (size_t)snprintf(buf + o, max - o, ",\"last_h\":%lu", (unsigned long)t->last_h);
        long d;
        if (state && o < max) {
            if (due_in(t, now, ok, &d))
                o += (size_t)snprintf(buf + o, max - o, ",\"due_in_h\":%ld,\"due\":%s", d, d <= 0 ? "true" : "false");
            o += (size_t)snprintf(buf + o, max - o, ",\"wiki\":\"%s/Maintenance-%s\"", CONFIG_P300_WIKI_URL,
                                  t->custom ? "room_filter" : t->id);
        }
        if (o < max)
            o += (size_t)snprintf(buf + o, max - o, "}");
    }
    xSemaphoreGive(lock);
    if (o + 2 < max)
        o += (size_t)snprintf(buf + o, max - o, "]");
    return o < max ? o : 0;
}

size_t maint_json(char *buf, size_t max) { return list(buf, max, true); }
size_t maint_backup_json(char *buf, size_t max) { return list(buf, max, false); }

bool maint_reset(const char *id)
{
    bool ok;
    uint32_t now = hours_now(&ok);
    if (!ok)
        return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    item *t = find(id);
    if (t)
        t->last_h = now;
    xSemaphoreGive(lock);
    if (t)
        save();
    return t != NULL;
}

static void enable(item *t, bool on, uint32_t now, bool ok)
{
    if (on && !t->enabled && t->last_h == 0xFFFFFFFFu && ok)
        t->last_h = now; /* counting starts when switched on */
    t->enabled = on;
}

const char *maint_update(const cJSON *o)
{
    bool ok;
    uint32_t now = hours_now(&ok);
    const char *err = NULL;
    xSemaphoreTake(lock, portMAX_DELAY);
    const cJSON *all = cJSON_GetObjectItemCaseSensitive(o, "enable_all");
    if (cJSON_IsBool(all))
        for (int i = 0; i < ms.n; i++)
            enable(&ms.it[i], cJSON_IsTrue(all), now, ok);
    const cJSON *items = cJSON_GetObjectItemCaseSensitive(o, "items"), *e;
    cJSON_ArrayForEach(e, items)
    {
        const cJSON *id = cJSON_GetObjectItemCaseSensitive(e, "id");
        item *t = cJSON_IsString(id) ? find(id->valuestring) : NULL;
        if (!t) {
            err = "unknown id";
            continue;
        }
        const cJSON *en = cJSON_GetObjectItemCaseSensitive(e, "enabled");
        const cJSON *iv = cJSON_GetObjectItemCaseSensitive(e, "interval_h");
        const cJSON *nm = cJSON_GetObjectItemCaseSensitive(e, "name");
        if (cJSON_IsNumber(iv) && iv->valuedouble >= 0 && iv->valuedouble <= 200000)
            t->interval_h = (uint32_t)iv->valuedouble;
        if (cJSON_IsString(nm) && t->custom && nm->valuestring[0] && strlen(nm->valuestring) < MAINT_NAME)
            snprintf(t->name, sizeof t->name, "%s", nm->valuestring);
        if (cJSON_IsBool(en))
            enable(t, cJSON_IsTrue(en), now, ok);
    }
    const cJSON *add = cJSON_GetObjectItemCaseSensitive(o, "add_room");
    if (cJSON_IsString(add) && add->valuestring[0]) {
        if (ms.n >= MAINT_MAX || strlen(add->valuestring) >= MAINT_NAME - 14) {
            err = "no room for another counter or name too long";
        } else {
            int k = 1;
            char id[16];
            do
                snprintf(id, sizeof id, "room_%d", k++);
            while (find(id));
            item *t = &ms.it[ms.n++];
            memset(t, 0, sizeof *t);
            snprintf(t->id, sizeof t->id, "%s", id);
            snprintf(t->name, sizeof t->name, "Raumfilter %s", add->valuestring);
            t->interval_h = 9000;
            t->custom = 1;
            t->last_h = 0xFFFFFFFFu;
            enable(t, true, now, ok);
        }
    }
    const cJSON *rm = cJSON_GetObjectItemCaseSensitive(o, "remove");
    if (cJSON_IsString(rm)) {
        item *t = find(rm->valuestring);
        if (!t || !t->custom) {
            err = "only room filters can be removed";
        } else {
            int i = (int)(t - ms.it);
            memmove(&ms.it[i], &ms.it[i + 1], (size_t)(ms.n - i - 1) * sizeof(item));
            ms.n--;
        }
    }
    xSemaphoreGive(lock);
    save();
    return err;
}

bool maint_restore(const cJSON *arr)
{
    if (!cJSON_IsArray(arr))
        return false;
    xSemaphoreTake(lock, portMAX_DELAY);
    const cJSON *e;
    cJSON_ArrayForEach(e, arr)
    {
        const cJSON *id = cJSON_GetObjectItemCaseSensitive(e, "id");
        const cJSON *nm = cJSON_GetObjectItemCaseSensitive(e, "name");
        if (!cJSON_IsString(id) || strlen(id->valuestring) >= 16)
            continue;
        item *t = find(id->valuestring);
        if (!t && !strncmp(id->valuestring, "room_", 5) && ms.n < MAINT_MAX) {
            t = &ms.it[ms.n++];
            memset(t, 0, sizeof *t);
            snprintf(t->id, sizeof t->id, "%s", id->valuestring);
            t->custom = 1;
        }
        if (!t)
            continue;
        if (t->custom && cJSON_IsString(nm) && strlen(nm->valuestring) < MAINT_NAME)
            snprintf(t->name, sizeof t->name, "%s", nm->valuestring);
        const cJSON *en = cJSON_GetObjectItemCaseSensitive(e, "enabled");
        const cJSON *iv = cJSON_GetObjectItemCaseSensitive(e, "interval_h");
        const cJSON *lh = cJSON_GetObjectItemCaseSensitive(e, "last_h");
        t->enabled = cJSON_IsTrue(en);
        if (cJSON_IsNumber(iv))
            t->interval_h = (uint32_t)iv->valuedouble;
        t->last_h = cJSON_IsNumber(lh) ? (uint32_t)lh->valuedouble : 0xFFFFFFFFu;
    }
    ms.asked = 1;
    xSemaphoreGive(lock);
    save();
    return true;
}

int maint_due(char *first, size_t max)
{
    bool ok;
    uint32_t now = hours_now(&ok);
    int n = 0;
    long best = 0;
    if (first && max)
        first[0] = 0;
    xSemaphoreTake(lock, portMAX_DELAY);
    for (int i = 0; i < ms.n; i++) {
        long d;
        if (!due_in(&ms.it[i], now, ok, &d))
            continue;
        if (d <= 0)
            n++;
        if (first && (!first[0] || d < best)) {
            best = d;
            snprintf(first, max, "%s", ms.it[i].name);
        }
    }
    xSemaphoreGive(lock);
    return n;
}

uint64_t maint_due_mask(char *list, size_t max)
{
    bool ok;
    uint32_t now = hours_now(&ok);
    uint64_t m = 0;
    size_t o = 0;
    if (max)
        list[0] = 0;
    xSemaphoreTake(lock, portMAX_DELAY);
    for (int i = 0; i < ms.n; i++) {
        long d;
        if (!due_in(&ms.it[i], now, ok, &d) || d > 0)
            continue;
        m |= 1ull << i;
        int n = snprintf(list + o, max - o, "- %s: %s/Maintenance-%s\n", ms.it[i].name, CONFIG_P300_WIKI_URL,
                         ms.it[i].custom ? "room_filter" : ms.it[i].id);
        if (n > 0 && (size_t)n < max - o)
            o += (size_t)n;
    }
    xSemaphoreGive(lock);
    return m;
}

bool maint_asked(void) { return ms.asked; }

void maint_set_asked(bool enable_all)
{
    if (enable_all) {
        cJSON *o = cJSON_CreateObject();
        cJSON_AddBoolToObject(o, "enable_all", true);
        maint_update(o);
        cJSON_Delete(o);
    }
    xSemaphoreTake(lock, portMAX_DELAY);
    ms.asked = 1;
    xSemaphoreGive(lock);
    save();
}
