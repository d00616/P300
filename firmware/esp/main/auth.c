#include "auth.h"

#include <stdio.h>
#include <string.h>

#include "cJSON.h"
#include "esp_log.h"
#include "json_util.h"
#include "esp_random.h"
#include "mbedtls/sha256.h"
#include "nvs.h"

static const char *TAG = "auth";

typedef struct {
    uint8_t used;
    uint8_t scopes;
    char name[AUTH_NAME];
    uint8_t hash[32];
} token_slot;

static token_slot slots[AUTH_TOKENS];

static void save(void)
{
    nvs_handle_t h;
    if (nvs_open("auth", NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_blob(h, "tokens", slots, sizeof slots);
    nvs_commit(h);
    nvs_close(h);
}

void auth_init(void)
{
    nvs_handle_t h;
    size_t len = sizeof slots;
    memset(slots, 0, sizeof slots);
    if (nvs_open("auth", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, "tokens", slots, &len) != ESP_OK || len != sizeof slots)
            memset(slots, 0, sizeof slots);
        nvs_close(h);
    }
    if (auth_setup_open())
        ESP_LOGW(TAG, "no API token yet: create the first one in the web UI (setup)");
}

bool auth_setup_open(void)
{
    for (int i = 0; i < AUTH_TOKENS; i++)
        if (slots[i].used)
            return false;
    return true;
}

static void sha256(const char *s, uint8_t out[32]) { mbedtls_sha256((const unsigned char *)s, strlen(s), out, 0); }

uint8_t auth_check(const char *token)
{
    if (!token || strlen(token) != AUTH_TOKEN_CHARS)
        return 0;
    uint8_t h[32];
    sha256(token, h);
    for (int i = 0; i < AUTH_TOKENS; i++) {
        if (!slots[i].used)
            continue;
        uint8_t diff = 0; /* constant time compare */
        for (int k = 0; k < 32; k++)
            diff |= (uint8_t)(h[k] ^ slots[i].hash[k]);
        if (!diff)
            return slots[i].scopes;
    }
    return 0;
}

static void b64url(const uint8_t *in, size_t n, char *out)
{
    static const char a[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789-_";
    size_t o = 0;
    for (size_t i = 0; i < n; i += 3) {
        uint32_t v = (uint32_t)in[i] << 16 | (i + 1 < n ? (uint32_t)in[i + 1] << 8 : 0) | (i + 2 < n ? in[i + 2] : 0);
        out[o++] = a[(v >> 18) & 63];
        out[o++] = a[(v >> 12) & 63];
        if (i + 1 < n)
            out[o++] = a[(v >> 6) & 63];
        if (i + 2 < n)
            out[o++] = a[v & 63];
    }
    out[o] = 0;
}

bool auth_create(const char *name, uint8_t scopes, char *out)
{
    for (int i = 0; i < AUTH_TOKENS; i++) {
        if (slots[i].used)
            continue;
        uint8_t rnd[32];
        esp_fill_random(rnd, sizeof rnd);
        b64url(rnd, sizeof rnd, out);
        slots[i].used = 1;
        slots[i].scopes = (uint8_t)(scopes & AUTH_ALL);
        snprintf(slots[i].name, sizeof slots[i].name, "%s", name && *name ? name : "token");
        sha256(out, slots[i].hash);
        save();
        return true;
    }
    return false;
}

bool auth_delete(uint8_t slot)
{
    if (slot >= AUTH_TOKENS || !slots[slot].used)
        return false;
    memset(&slots[slot], 0, sizeof slots[slot]);
    save();
    return true;
}

void auth_reset(void)
{
    memset(slots, 0, sizeof slots);
    save();
}

/* names are restricted to safe characters when created (web.c), so they need no escaping here */
size_t auth_list_json(char *buf, size_t max)
{
    size_t o = 0;
    o += (size_t)snprintf(buf + o, max - o, "[");
    bool first = true;
    for (int i = 0; i < AUTH_TOKENS && o < max; i++) {
        if (!slots[i].used)
            continue;
        o += (size_t)snprintf(buf + o, max - o, "%s{\"slot\":%d,\"name\":\"%s\",\"scopes\":%u}", first ? "" : ",", i,
                              slots[i].name, slots[i].scopes);
        first = false;
    }
    if (o < max)
        o += (size_t)snprintf(buf + o, max - o, "]");
    return o < max ? o : 0;
}

size_t auth_backup_json(char *buf, size_t max)
{
    size_t o = 0;
    o += (size_t)snprintf(buf + o, max - o, "[");
    bool first = true;
    for (int i = 0; i < AUTH_TOKENS && o < max; i++) {
        if (!slots[i].used)
            continue;
        char hx[65];
        for (int k = 0; k < 32; k++)
            sprintf(hx + 2 * k, "%02x", slots[i].hash[k]);
        o += (size_t)snprintf(buf + o, max - o, "%s{\"name\":\"%s\",\"scopes\":%u,\"sha256\":\"%s\"}", first ? "" : ",",
                              slots[i].name, slots[i].scopes, hx);
        first = false;
    }
    if (o < max)
        o += (size_t)snprintf(buf + o, max - o, "]");
    return o < max ? o : 0;
}

bool auth_restore_json(const cJSON *arr)
{
    token_slot n[AUTH_TOKENS];
    memset(n, 0, sizeof n);
    int i = 0;
    const cJSON *t;
    cJSON_ArrayForEach(t, arr)
    {
        const cJSON *name = cJSON_GetObjectItemCaseSensitive(t, "name");
        const cJSON *sc = cJSON_GetObjectItemCaseSensitive(t, "scopes");
        const cJSON *h = cJSON_GetObjectItemCaseSensitive(t, "sha256");
        if (i >= AUTH_TOKENS || !cJSON_IsString(name) || !cJSON_IsNumber(sc) || !cJSON_IsString(h) ||
            hex_parse(h->valuestring, n[i].hash, sizeof n[i].hash) != 32 || sc->valueint < 1 || sc->valueint > AUTH_ALL)
            return false;
        for (const char *c = name->valuestring; *c; c++)
            if (!((*c >= 'a' && *c <= 'z') || (*c >= 'A' && *c <= 'Z') || (*c >= '0' && *c <= '9') || strchr(" -_.", *c)))
                return false;
        n[i].used = 1;
        n[i].scopes = (uint8_t)sc->valueint;
        snprintf(n[i].name, sizeof n[i].name, "%s", name->valuestring);
        i++;
    }
    memcpy(slots, n, sizeof slots);
    save();
    return true;
}
