#include "net.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "settings.h"
#include <stdlib.h>
#include <time.h>
#include "driver/gpio.h"
#include "esp_wifi.h"
#include "sdkconfig.h"
#include "nvs.h"
#include "auth.h"
#include "mdns.h"

static const char *TAG = "net";
static bool setup_mode;
static char ssid[33], pass[65];
static char node[16], host[16];
static volatile bool connected, time_ok;

static bool load(void)
{
    nvs_handle_t h;
    if (nvs_open("net", NVS_READONLY, &h) != ESP_OK)
        return false;
    size_t ls = sizeof ssid, lp = sizeof pass;
    bool ok = nvs_get_str(h, "ssid", ssid, &ls) == ESP_OK && nvs_get_str(h, "pass", pass, &lp) == ESP_OK && ssid[0];
    nvs_close(h);
    return ok;
}

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (setup_mode)
        return; /* the station interface is only used for scanning */
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START)
        esp_wifi_connect();
    else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        connected = false;
        esp_wifi_connect(); /* retry for ever; the unit runs without network anyway */
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        connected = true;
        ESP_LOGI(TAG, "connected to %s, " IPSTR, ssid, IP2STR(&((ip_event_got_ip_t *)data)->ip_info.ip));
    }
}

static void time_synced(struct timeval *tv)
{
    (void)tv;
    time_ok = true;
}

static void sntp_start(void)
{
    static char server[64];
    snprintf(server, sizeof server, "%s", settings()->ntp[0] ? settings()->ntp : "pool.ntp.org");
    esp_sntp_config_t c = ESP_NETIF_SNTP_DEFAULT_CONFIG(server);
    c.sync_cb = time_synced;
    esp_netif_sntp_init(&c);
}

/* Antenna switch of the XIAO (Kconfig): must be set before the radio starts */
static void antenna_apply(void)
{
#if CONFIG_P300_ANT_ENABLE_GPIO >= 0 && CONFIG_P300_ANT_SELECT_GPIO >= 0
    gpio_reset_pin(CONFIG_P300_ANT_ENABLE_GPIO);
    gpio_set_direction(CONFIG_P300_ANT_ENABLE_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(CONFIG_P300_ANT_ENABLE_GPIO, 0);
    gpio_reset_pin(CONFIG_P300_ANT_SELECT_GPIO);
    gpio_set_direction(CONFIG_P300_ANT_SELECT_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(CONFIG_P300_ANT_SELECT_GPIO, settings()->antenna ? 1 : 0);
    ESP_LOGI(TAG, "antenna: %s", settings()->antenna ? "external (U.FL)" : "on the module");
#endif
}

void net_start(void)
{
    antenna_apply();
    setenv("TZ", settings()->tz, 1);
    tzset();
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(node, sizeof node, "p300_%02x%02x%02x", mac[3], mac[4], mac[5]);
    snprintf(host, sizeof host, "p300-%02x%02x%02x", mac[3], mac[4], mac[5]); /* no underscore: valid host name */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    /* A module without a token is not claimed yet: it never joins a network in that state, so the first token can
     * only be created by someone next to the device (setup access point), never by someone else on the LAN. */
    if (load() && !auth_setup_open()) {
        esp_netif_t *sta = esp_netif_create_default_wifi_sta();
        esp_netif_set_hostname(sta, host); /* name at the DHCP server, e.g. p300-xxxxxx.fritz.box */
        wifi_config_t wc = {0};
        strncpy((char *)wc.sta.ssid, ssid, sizeof wc.sta.ssid);
        strncpy((char *)wc.sta.password, pass, sizeof wc.sta.password);
        /* Several access points with the same name (mesh, repeater): scan all channels and take the strongest,
         * not the first one found (default fast scan). Matters inside the metal housing of the unit. */
        wc.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
        wc.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
        sntp_start();
        if (mdns_init() == ESP_OK) {
            mdns_hostname_set(host);
            mdns_instance_name_set(settings()->name);
            mdns_service_add(NULL, settings()->https ? "_https" : "_http", "_tcp", settings()->https ? 443 : 80, NULL, 0);
        }
    } else {
        setup_mode = true;
        esp_netif_create_default_wifi_ap();
        esp_netif_create_default_wifi_sta(); /* only for the network scan of the setup */
        uint8_t mac[6];
        esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
        wifi_config_t wc = {.ap = {.channel = 6, .max_connection = 2, .authmode = WIFI_AUTH_OPEN}};
        int n = snprintf((char *)wc.ap.ssid, sizeof wc.ap.ssid, "P300-%02X%02X%02X", mac[3], mac[4], mac[5]);
        wc.ap.ssid_len = (uint8_t)n;
        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_APSTA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wc));
        ESP_LOGW(TAG, "no network stored: setup access point %s, http://192.168.4.1/", wc.ap.ssid);
    }
    ESP_ERROR_CHECK(esp_wifi_start());
}

bool net_setup_mode(void) { return setup_mode; }
bool net_time_valid(void) { return time_ok; }
bool net_connected(void) { return connected; }
const char *net_node_id(void) { return node; }
const char *net_host(void) { return host; }

size_t net_scan_json(char *buf, size_t max)
{
    wifi_scan_config_t sc = {0};
    uint16_t n = 12;
    wifi_ap_record_t *ap = calloc(n, sizeof *ap);
    size_t o = 0;
    if (!ap || max < 3)
        goto out;
    buf[o++] = '[';
    if (esp_wifi_scan_start(&sc, true) == ESP_OK && esp_wifi_scan_get_ap_records(&n, ap) == ESP_OK)
        for (uint16_t i = 0; i < n; i++) {
            /* Records come sorted by signal: list each name once (the strongest); several access points with the
             * same name are one network to the user, the connection picks the strongest anyway. */
            bool dup = false;
            for (uint16_t j = 0; j < i && !dup; j++)
                dup = !strcmp((const char *)ap[j].ssid, (const char *)ap[i].ssid);
            if (dup)
                continue;
            char name[70];
            size_t k = 0;
            for (const uint8_t *p = ap[i].ssid; *p && k + 7 < sizeof name; p++) { /* JSON string */
                if (*p == '"' || *p == '\\' || *p < 0x20) /* UTF-8 bytes pass through */
                    k += (size_t)snprintf(name + k, sizeof name - k, "\\u%04x", *p);
                else
                    name[k++] = (char)*p;
            }
            name[k] = 0;
            if (!k)
                continue;
            int w = snprintf(buf + o, max - o, "%s{\"ssid\":\"%s\",\"rssi\":%d,\"open\":%s}", o > 1 ? "," : "", name,
                             ap[i].rssi, ap[i].authmode == WIFI_AUTH_OPEN ? "true" : "false");
            if (w < 0 || (size_t)w + 2 >= max - o)
                break;
            o += (size_t)w;
        }
    buf[o++] = ']';
    buf[o] = 0;
out:
    free(ap);
    return o;
}
const char *net_ssid(void) { return ssid; }
const char *net_password(void) { return pass; }

bool net_set_wifi(const char *s, const char *p)
{
    if (!s || !*s || strlen(s) > 32 || (p && strlen(p) > 64))
        return false;
    nvs_handle_t h;
    if (nvs_open("net", NVS_READWRITE, &h) != ESP_OK)
        return false;
    bool ok = nvs_set_str(h, "ssid", s) == ESP_OK && nvs_set_str(h, "pass", p ? p : "") == ESP_OK &&
              nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok; /* takes effect after the restart the caller triggers */
}

void net_reset(void)
{
    nvs_handle_t h;
    if (nvs_open("net", NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
}
