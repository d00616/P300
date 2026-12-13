/* Read-only tap of the AVR link, see tap.h */
#include "tap.h"

#include <errno.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "protocol.h"

static const char *TAG = "tap";

static RingbufHandle_t rb;
static volatile bool active;         /* records are queued only while a client streams */
static atomic_bool busy;             /* a session is open (waiting or streaming) */
static atomic_uint_fast32_t lost;
static void (*connect_cb)(void);
static uint32_t allowed_ip;
static char token_hex[33];

void tap_init(void (*on_connect)(void)) { connect_cb = on_connect; }

static uint32_t ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

static bool queue(uint8_t dir, const uint8_t *data, size_t n)
{
    uint8_t rec[7 + 255];
    uint32_t t = ms();
    rec[0] = 0xD5;
    rec[1] = dir;
    memcpy(rec + 2, &t, 4); /* little endian target */
    rec[6] = (uint8_t)n;
    memcpy(rec + 7, data, n);
    return xRingbufferSend(rb, rec, 7 + n, 0) == pdTRUE;
}

void tap_feed(uint8_t dir, const uint8_t *data, size_t n)
{
    if (!active)
        return;
    while (n) {
        size_t k = n > 255 ? 255 : n;
        if (!queue(dir, data, k))
            atomic_fetch_add(&lost, 1);
        data += k;
        n -= k;
    }
}

static bool send_all(int s, const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n) {
        int k = send(s, b, n, 0);
        if (k <= 0)
            return false;
        b += k;
        n -= (size_t)k;
    }
    return true;
}

static void set_timeout(int s, int opt, int sec)
{
    struct timeval tv = {.tv_sec = sec};
    setsockopt(s, SOL_SOCKET, opt, &tv, sizeof tv);
}

/* the address of an accepted connection as IPv4 (also IPv4-mapped IPv6) */
static bool peer_ipv4(const struct sockaddr_storage *a, uint32_t *ip)
{
    if (a->ss_family == AF_INET) {
        *ip = ((const struct sockaddr_in *)a)->sin_addr.s_addr;
        return true;
    }
#if LWIP_IPV6
    if (a->ss_family == AF_INET6) {
        const struct sockaddr_in6 *a6 = (const struct sockaddr_in6 *)a;
        const uint8_t *b = a6->sin6_addr.s6_addr;
        static const uint8_t MAPPED[12] = {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xFF, 0xFF};
        if (memcmp(b, MAPPED, 12) == 0) {
            memcpy(ip, b + 12, 4);
            return true;
        }
    }
#endif
    return false;
}

/* reads the token line; true if it matches (compared in constant time) */
static bool check_token(int c)
{
    char line[40];
    size_t n = 0;
    set_timeout(c, SO_RCVTIMEO, TAP_TOKEN_S);
    int64_t end = esp_timer_get_time() + TAP_TOKEN_S * 1000000LL;
    while (n < sizeof line && esp_timer_get_time() < end) {
        int k = recv(c, line + n, 1, 0);
        if (k <= 0)
            return false;
        if (line[n] == '\n')
            break;
        n++;
    }
    if (n && line[n - 1] == '\r')
        n--;
    if (n != 32)
        return false;
    uint8_t diff = 0;
    for (size_t i = 0; i < 32; i++)
        diff |= (uint8_t)(line[i] ^ token_hex[i]);
    return diff == 0;
}

static void stream(int c)
{
    atomic_store(&lost, 0);
    active = true;
    char info[48];
    int n = snprintf(info, sizeof info, "P300 tap 1 proto %d", PROTO_VERSION);
    bool ok = queue(TAP_INFO, (const uint8_t *)info, (size_t)n);
    if (connect_cb)
        connect_cb(); /* e.g. CMD_GET_STATUS: the AVR sends all current values */
    set_timeout(c, SO_SNDTIMEO, 5);
    while (ok) {
        uint32_t l = atomic_exchange(&lost, 0);
        if (l) {
            uint8_t rec[11] = {0xD5, TAP_LOST};
            uint32_t t = ms();
            memcpy(rec + 2, &t, 4);
            rec[6] = 4;
            memcpy(rec + 7, &l, 4);
            ok = send_all(c, rec, sizeof rec);
        }
        size_t sz;
        void *item = xRingbufferReceive(rb, &sz, pdMS_TO_TICKS(500));
        if (item) {
            ok = ok && send_all(c, item, sz);
            vRingbufferReturnItem(rb, item);
            continue;
        }
        /* idle: has the client gone? */
        char x;
        int k = recv(c, &x, 1, MSG_DONTWAIT);
        if (k == 0 || (k < 0 && errno != EAGAIN && errno != EWOULDBLOCK))
            ok = false;
    }
    active = false;
    /* drain what the feeders queued meanwhile */
    for (size_t sz; ; ) {
        void *item = xRingbufferReceive(rb, &sz, 0);
        if (!item)
            break;
        vRingbufferReturnItem(rb, item);
    }
}

static void session_task(void *arg)
{
    int l = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    struct sockaddr_in a = {.sin_family = AF_INET, .sin_port = htons(TAP_PORT), .sin_addr.s_addr = htonl(INADDR_ANY)};
    int one = 1;
    if (l >= 0)
        setsockopt(l, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    if (l < 0 || bind(l, (struct sockaddr *)&a, sizeof a) != 0 || listen(l, 1) != 0) {
        ESP_LOGW(TAG, "port %d: %d", TAP_PORT, errno);
        goto out;
    }
    int64_t end = esp_timer_get_time() + TAP_ACCEPT_S * 1000000LL;
    while (esp_timer_get_time() < end) {
        fd_set fs;
        FD_ZERO(&fs);
        FD_SET(l, &fs);
        struct timeval tv = {.tv_sec = 1};
        if (select(l + 1, &fs, NULL, NULL, &tv) <= 0)
            continue;
        struct sockaddr_storage pa;
        socklen_t pl = sizeof pa;
        int c = accept(l, (struct sockaddr *)&pa, &pl);
        if (c < 0)
            continue;
        uint32_t ip;
        if (!peer_ipv4(&pa, &ip) || ip != allowed_ip) {
            close(c); /* another address: ignored, the session keeps waiting for the right one */
            continue;
        }
        close(l);
        l = -1;
        bool good = check_token(c);
        memset(token_hex, 0, sizeof token_hex); /* used up, also by a wrong one */
        if (good) {
            ESP_LOGI(TAG, "session started");
            setsockopt(c, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
            stream(c);
            ESP_LOGI(TAG, "session ended");
        }
        shutdown(c, SHUT_RDWR);
        close(c);
        break;
    }
out:
    if (l >= 0)
        close(l);
    memset(token_hex, 0, sizeof token_hex);
    atomic_store(&busy, false);
    vTaskDelete(NULL);
}

const char *tap_open(uint32_t client_ip, char *token)
{
    if (!rb && !(rb = xRingbufferCreate(TAP_BUF_BYTES, RINGBUF_TYPE_NOSPLIT)))
        return "out of memory";
    bool expected = false;
    if (!atomic_compare_exchange_strong(&busy, &expected, true))
        return "a tap session is already open";
    uint8_t rnd[16];
    esp_fill_random(rnd, sizeof rnd);
    for (int i = 0; i < 16; i++)
        snprintf(token_hex + 2 * i, 3, "%02x", rnd[i]);
    allowed_ip = client_ip;
    memcpy(token, token_hex, 33);
    if (xTaskCreate(session_task, "tap", 4096, NULL, 3, NULL) != pdPASS) {
        memset(token_hex, 0, sizeof token_hex);
        atomic_store(&busy, false);
        return "out of memory";
    }
    return NULL;
}
