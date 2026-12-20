/*
 * Mode on the P300-ESP32 mainboard: link to the AVR (1 Mbit/s 8N1, frames lib/proto.c, contract lib/protocol.h,
 * description firmware/avr/PROTOCOL.md).
 *
 * - The AVR pushes MSG_STATUS / MSG_TEMPS / MSG_FANS; the register model of the original (Reg 0-47) is read every
 *   2 s with CMD_P300_READ, so state, level and bypass mean exactly what the remote control sees.
 * - Commands wait for their ACK (and the answer message, if any); one request at a time, 3 tries.
 * - EV_BUTTON_LONG (SW1 held >= 10 s): Wi-Fi and tokens are reset, the XIAO restarts into the setup access point.
 * - MSG_INFO with INFO_DEFAULTS (new or erased AVR): the latest backup version is restored automatically.
 * - The local time goes to the RTC of the AVR after the first NTP sync and every hour (DST changes).
 * - AVR firmware: the AVR has no network and no update path of its own. It always gets exactly the image embedded
 *   in the running XIAO firmware (same release, lib/avr_image.h), also an older one after a rollback (downgrade).
 *   If the AVR does not answer at start (blank) or reports another CRC in msg_info.fw_crc, the XIAO flashes it over
 *   UPDI (lib/updi.c, only the pages of the image, the EEPROM is kept). A blank AVR then starts with defaults and
 *   reports INFO_DEFAULTS, and the XIAO restores the latest backup into it. With the image the fuses BOOTSIZE/CODESIZE
 *   are set (settings in the AVR flash); an AVR that reports INFO_STORE_FUSES with the right image only gets them.
 * - EV_STORE_BEGIN: the AVR writes its settings to the flash and loses received bytes meanwhile; nothing is sent until
 *   EV_STORE_END (at most STORE_HOLD_MS).
 */
#include <stdio.h>
#include <stdlib.h>
#include <stddef.h>
#include <string.h>
#include <time.h>

#include "auth.h"
#include "cJSON.h"
#include "co2log.h"
#include "device_ops.h"
#include "driver/uart.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "nvs.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "avr_image.h"
#include "updi_port.h"
#include "json_util.h"
#include "mqtt.h"
#include "net.h"
#include "tap.h"
#include "p300_import.h"
#include "p300_level.h"
#include "p300_regs.h"
#include "proto.h"
#include "sdkconfig.h"
#include "store.h"
#include "settings.h"

static const char *TAG = "avr";

#define UART_AVR UART_NUM_1
#define REQ_TIMEOUT_MS 300
#define REQ_TRIES 3

static SemaphoreHandle_t state_lock, tx_lock, req_lock, req_done;
static uint8_t tx_seq;

/* cache, under state_lock */
static msg_info info;
static msg_status st;
static msg_temps temps;
static msg_fans fans;
static uint8_t regs[P300_REGS];
static msg_node_presence presence;
static msg_co2 co2;
static uint32_t co2_ms;
static msg_demand dem;
static uint32_t dem_ms;
/* runtime values of the XIAO, sent again every 30 s (an AVR restart forgets them): exact flow (Home Assistant
 * control, 0xFFFF none), CO2 target of the demand mode (0xFFFF = profile) */
static volatile uint16_t ext_flow = 0xFFFF, ext_co2 = 0xFFFF;
/* runtime CO2 target (Home Assistant, Zigbee): holds until the level changes or a timer program starts (user
 * 10.12.2026); the AVR drops it at a level change itself, a program start with the same level is sent here */
static uint8_t co2_set_level = 0xFF;
static int8_t co2_set_prog = -1;
static volatile bool co2_drop;
static int32_t cfg_demand, cfg_bp_goal, cfg_bp_dew, cfg_prof_co2[3], cfg_flow_l1, cfg_flow_l3;
static msg_pressure pres;
static msg_analog ana;
static uint32_t pres_ms;
static bool have_ana;
#define NODE_KINDS 4 /* NODE_SHT45..NODE_SPS30: one slot per sensor kind, a port carries several */
static struct {
    uint8_t len;
    uint8_t d[sizeof(node_sps30)];
    uint32_t ms; /* 0: no reading yet */
} node[NODE_PORTS][NODE_KINDS];
static uint32_t manual_closed_ms; /* EV_MANUAL_CLOSED: fan test ended because the housing is closed */
static int32_t smap = SMAP_DEFAULT, rview; /* CFG_SENSOR_MAP / CFG_REMOTE_VIEW, read every 30 s and after a change */
static bool have_smap;
static volatile bool smap_stale = true;
/* Runtime state of the XIAO (Home Assistant flow, external CO2 target) to the AVR once after either controller
 * started: the XIAO at its first MSG_INFO, the AVR when its uptime goes back (user 12.12.2026: compare the state at
 * a start instead of sending it every 30 s; before, a restart of the XIAO left the AVR holding a Home Assistant flow
 * that no level ended any more, 170 m3/h for 8 h with the remote control on off) */
static volatile bool resync = true;
/* VOC baselines of the AVR (msg_gas_state, 19.12.2026): the last report in RAM that survives a restart of the XIAO
 * (crash, restart; not a power cut), given back after the AVR restarted if not older than GAS_MAX_AGE_S (Sensirion:
 * resume only after an interruption of up to 10 min). The time keeps running over a software restart (RTC).
 * An update runs the update firmware in between, which uses that RAM itself (20.12.2026: "none kept" after an
 * update): just before it the states go into the NVS (one write per update), the new firmware takes them back once
 * and counts them valid while it runs less than GAS_NVS_UP_S (the download takes about a minute). */
#define GAS_MAGIC 0x47415331u
#define GAS_MAX_AGE_S 600
#define GAS_NVS_UP_S 480
#define GAS_NVS_NS "p300gas"
typedef struct {
    uint32_t magic;
    int64_t t;           /* time() of the report */
    msg_gas_state s;
    uint32_t crc;
} gas_keep_t;
static RTC_NOINIT_ATTR gas_keep_t gas_keep;
static volatile bool gas_sync; /* the AVR restarted: send the states once */
static char gas_note[64] = "none";
static uint32_t gas_crc(void) { return esp_rom_crc32_le(0, (const uint8_t *)&gas_keep, offsetof(gas_keep_t, crc)); }
static uint32_t gas_rx; /* MSG_GAS_STATE since the start of the XIAO */
static bool gas_nvs; /* gas_keep came from the NVS (update): its time does not count, the uptime does */

void avr_keep_for_update(void)
{
    nvs_handle_t h;
    if (gas_keep.magic != GAS_MAGIC || gas_keep.crc != gas_crc() || nvs_open(GAS_NVS_NS, NVS_READWRITE, &h) != ESP_OK)
        return;
    gas_keep_t k = gas_keep;
    if (nvs_set_blob(h, "keep", &k, sizeof k) == ESP_OK)
        nvs_commit(h);
    nvs_close(h);
}

/* once after the start: states kept over an update (the RTC copy is lost then) */
static void gas_from_nvs(void)
{
    nvs_handle_t h;
    if (nvs_open(GAS_NVS_NS, NVS_READWRITE, &h) != ESP_OK)
        return;
    gas_keep_t k;
    size_t len = sizeof k;
    if (nvs_get_blob(h, "keep", &k, &len) == ESP_OK) {
        nvs_erase_key(h, "keep"); /* only once */
        nvs_commit(h);
        if (len == sizeof k && (gas_keep.magic != GAS_MAGIC || gas_keep.crc != gas_crc())) {
            gas_keep = k;
            if (gas_keep.magic == GAS_MAGIC && gas_keep.crc == gas_crc())
                gas_nvs = true;
        }
    }
    nvs_close(h);
}
static int32_t manual_closed_mpa;
static bool have_info, have_status, have_temps, have_fans, have_regs, have_presence, have_calmsg;
static uint32_t info_ms; /* when MSG_INFO came (AVR uptime) */
static msg_calibration calmsg; /* last calibration report (step, point) */
static bool started_with_defaults;
static char restore_state[72] = "none";
static volatile uint32_t last_rx_ms;
static volatile uint32_t hold_until_ms; /* EV_STORE_BEGIN: no frames to the AVR until then, 0 = none */

/* the one outstanding request */
static struct {
    volatile bool active;
    uint8_t seq, cmd, want;     /* want: message type expected after the ACK, 0 = ACK only */
    volatile uint8_t result;    /* proto_result, 0xFF = no answer */
    volatile bool acked;
    uint8_t buf[PROTO_MAX_PAYLOAD];
    volatile uint8_t len;
} req;

static uint32_t now_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }

#ifdef HAVE_AVR_IMAGE
extern const uint8_t avr_img_start[] asm("_binary_p300_avr_img_start");
extern const uint8_t avr_img_end[] asm("_binary_p300_avr_img_end");
#endif
static bool embedded_ok;
static uint16_t embedded_crc;
static avr_image embedded;
static volatile bool flashing;
static volatile bool fw_failed, restoring; /* for the LED */
static char fw_state[64] = "unknown";

static void embedded_init(void)
{
#ifdef HAVE_AVR_IMAGE
    embedded_ok = avr_image_parse(avr_img_start, (size_t)(avr_img_end - avr_img_start), UPDI_AVR128DA48.flash_size,
                                  &embedded);
    embedded_crc = embedded.crc;
    if (!embedded_ok)
        ESP_LOGE("avr", "embedded AVR image invalid");
#endif
}

/* ---------------------------------------------------------------- lib/proto.h platform part */
static bool send_frame(uint8_t type, const void *payload, uint8_t len, uint8_t *seq_out)
{
    uint8_t frame[PROTO_MAX_PAYLOAD + 6];
    for (uint32_t h; (h = hold_until_ms) && (int32_t)(h - now_ms()) > 0;)
        vTaskDelay(pdMS_TO_TICKS(5));
    xSemaphoreTake(tx_lock, portMAX_DELAY);
    uint8_t seq = tx_seq++;
    if (seq_out)
        *seq_out = seq;
    uint16_t n = proto_build(frame, type, seq, payload, len);
    bool ok = uart_write_bytes(UART_AVR, frame, n) == n;
    tap_feed(TAP_TX, frame, n);
    xSemaphoreGive(tx_lock);
    return ok;
}

bool proto_send(uint8_t type, const void *payload, uint8_t len) { return send_frame(type, payload, len, NULL); }
void proto_ack(uint8_t ref_seq, uint8_t ref_type, uint8_t result) { (void)ref_seq, (void)ref_type, (void)result; }
void app_handle_command(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len)
{
    (void)type, (void)seq, (void)payload, (void)len; /* the AVR sends no commands to the XIAO */
}

/* Sends a command and waits for the ACK and, if want != 0, the answer message (copied to out, up to out_max).
 * Returns the proto_result (RES_OK = 0), or 0xFF if the AVR did not answer. */
static uint8_t request(uint8_t cmd, const void *payload, uint8_t len, uint8_t want, void *out, uint8_t out_max,
                       uint8_t *out_len)
{
    xSemaphoreTake(req_lock, portMAX_DELAY);
    uint8_t res = 0xFF;
    for (int t = 0; t < REQ_TRIES && res == 0xFF; t++) {
        xSemaphoreTake(req_done, 0); /* clear a stale signal */
        req.cmd = cmd;
        req.want = want;
        req.result = 0xFF;
        req.acked = false;
        req.len = 0;
        req.active = true;
        uint8_t seq;
        xSemaphoreTake(tx_lock, portMAX_DELAY); /* seq must be known before the ACK can arrive */
        req.seq = tx_seq;
        xSemaphoreGive(tx_lock);
        if (!send_frame(cmd, payload, len, &seq) || seq != req.seq) {
            req.active = false;
            continue;
        }
        if (xSemaphoreTake(req_done, pdMS_TO_TICKS(REQ_TIMEOUT_MS)) == pdTRUE)
            res = req.result;
        req.active = false;
    }
    if (res == RES_OK && want && out) {
        uint8_t n = req.len < out_max ? req.len : out_max;
        memcpy(out, req.buf, n);
        if (out_len)
            *out_len = n;
    }
    xSemaphoreGive(req_lock);
    return res;
}

/* ---------------------------------------------------------------- receiving */
static void restore_task(void *arg);

static void reset_task(void *arg)
{
    ESP_LOGW(TAG, "button held: Wi-Fi and tokens reset");
    auth_reset();
    net_reset();
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_restart();
}

static void handle(uint8_t type, const uint8_t *p, uint8_t len)
{
    last_rx_ms = now_ms();
    if (type == MSG_ACK && len >= sizeof(msg_ack)) {
        const msg_ack *a = (const msg_ack *)p;
        if (req.active && a->ref_seq == req.seq && a->ref_type == req.cmd) {
            req.result = a->result;
            req.acked = true;
            if (a->result != RES_OK || !req.want)
                xSemaphoreGive(req_done);
        }
        return;
    }
    if (req.active && req.acked && type == req.want) {
        memcpy(req.buf, p, len);
        req.len = len;
        xSemaphoreGive(req_done);
    }
    /* history file writes (rare) outside the state lock */
    if (type == MSG_CO2_DAY && len >= sizeof(msg_co2_day)) {
        msg_co2_day d;
        memcpy(&d, p, sizeof d);
        co2log_day(&d);
        return;
    }
    if (type == MSG_CO2_EVENT && len >= sizeof(msg_co2_event)) {
        msg_co2_event e;
        memcpy(&e, p, sizeof e);
        ESP_LOGI(TAG, "CO2 event %u port %u value %d ref %u", e.code, e.port, e.value, e.ref_ppm);
        co2log_event(&e);
        return;
    }
    xSemaphoreTake(state_lock, portMAX_DELAY);
    switch (type) {
    case MSG_INFO:
        if (len >= sizeof info) {
            bool was = have_info;
            uint32_t up = info.uptime_s;
            memcpy(&info, p, sizeof info);
            if (!was || info.uptime_s < up)
                resync = gas_sync = true;
            info_ms = now_ms();
            have_info = true;
            if (!was && (info.state_flags & INFO_DEFAULTS)) {
                started_with_defaults = true;
                restoring = true;
                xTaskCreate(restore_task, "restore", 6144, NULL, 3, NULL);
            }
        }
        break;
    case MSG_STATUS:
        if (len >= sizeof st) {
            memcpy(&st, p, sizeof st);
            have_status = true;
            if (ext_co2 != 0xFFFF && (st.p300_level != co2_set_level || (st.program >= 0 && st.program != co2_set_prog))) {
                ext_co2 = 0xFFFF;
                co2_drop = true;
            }
            co2_set_level = st.p300_level;
            co2_set_prog = st.program;
        }
        break;
    case MSG_TEMPS:
        if (len >= sizeof temps) {
            memcpy(&temps, p, sizeof temps);
            have_temps = true;
        }
        break;
    case MSG_CALIBRATION:
        if (len >= sizeof calmsg) {
            memcpy(&calmsg, p, sizeof calmsg);
            have_calmsg = true;
        }
        break;
    case MSG_FANS:
        if (len >= sizeof fans) {
            memcpy(&fans, p, sizeof fans);
            have_fans = true;
        }
        break;
    case MSG_PRESSURE: /* version 7 frames end before j7_zero_1_mv */
        if (len >= offsetof(msg_pressure, j7_zero_1_mv)) {
            memset(&pres, 0, sizeof pres);
            memcpy(&pres, p, len < sizeof pres ? len : sizeof pres);
            pres_ms = now_ms();
        }
        break;
    case MSG_ANALOG:
        if (len >= offsetof(msg_analog, mcu_c10)) { /* older AVR firmware without the die temperature */
            ana.mcu_c10 = PROTO_INVALID_I16;
            ana.ram_free = 0;
            memcpy(&ana, p, len < sizeof ana ? len : sizeof ana);
            have_ana = true;
        }
        break;
    case MSG_NODE:
        if (len >= sizeof(msg_node_hdr) && p[0] < NODE_PORTS && p[1] >= 1 && p[1] <= NODE_KINDS) {
            uint8_t n = (uint8_t)(len - sizeof(msg_node_hdr));
            if (n > sizeof node[0][0].d)
                n = sizeof node[0][0].d;
            uint32_t ms = now_ms();
            node[p[0]][p[1] - 1].len = n;
            memcpy(node[p[0]][p[1] - 1].d, p + sizeof(msg_node_hdr), n);
            node[p[0]][p[1] - 1].ms = ms ? ms : 1;
        }
        break;
    case MSG_GAS_STATE:
        if (len >= sizeof(msg_gas_state)) {
            memcpy(&gas_keep.s, p, sizeof gas_keep.s);
            gas_keep.t = (int64_t)time(NULL);
            gas_keep.magic = GAS_MAGIC;
            gas_keep.crc = gas_crc();
            gas_rx++;
            gas_nvs = false;
        }
        break;
    case MSG_NODE_PRESENCE:
        if (len >= sizeof presence) {
            memcpy(&presence, p, sizeof presence);
            have_presence = true;
            for (int i = 0; i < NODE_PORTS; i++) /* a removed sensor drops out of the list */
                for (int k = 0; k < NODE_KINDS; k++)
                    if (!(presence.kinds[i] & (1u << k)))
                        node[i][k].ms = 0;
        }
        break;
    case MSG_EVENT:
        if (len >= sizeof(msg_event)) {
            msg_event e;
            memcpy(&e, p, sizeof e);
            if (e.code == EV_MANUAL_CLOSED) {
                manual_closed_ms = now_ms() | 1u;
                manual_closed_mpa = e.arg;
            } else if (e.code == EV_BUTTON_LONG)
                xTaskCreate(reset_task, "reset", 3072, NULL, 5, NULL);
            else if (e.code == EV_STORE_BEGIN)
                hold_until_ms = (now_ms() + STORE_HOLD_MS) | 1u;
            else if (e.code == EV_STORE_END) {
                hold_until_ms = 0;
                if (e.arg)
                    ESP_LOGW(TAG, "AVR settings not stored in its flash (%ld)", (long)e.arg);
            }
        }
        break;
    case MSG_DEMAND:
        if (len >= sizeof dem) {
            memcpy(&dem, p, sizeof dem);
            dem_ms = now_ms();
        }
        break;
    case MSG_CO2:
        if (len >= sizeof co2) {
            memcpy(&co2, p, sizeof co2);
            co2_ms = now_ms();
        }
        break;
    default:
        break;
    }
    xSemaphoreGive(state_lock);
}

static void rx_task(void *arg)
{
    static proto_parser parser;
    uint8_t buf[128];
    for (;;) {
        /* wait for one byte, then take what is there without waiting: reading sizeof buf with a timeout held the rest
         * of a frame over 128 bytes for 20 ms, and the parser dropped it after PROTO_INTERBYTE_TIMEOUT_MS (5 ms)
         * (11.12.2026: CMD_GET_CONFIG_ALL never answered, backups without the AVR part) */
        int n = uart_read_bytes(UART_AVR, buf, 1, pdMS_TO_TICKS(20));
        if (n == 1) {
            size_t avail = 0;
            uart_get_buffered_data_len(UART_AVR, &avail);
            if (avail > sizeof buf - 1)
                avail = sizeof buf - 1;
            if (avail) {
                int m = uart_read_bytes(UART_AVR, buf + 1, avail, 0);
                if (m > 0)
                    n += m;
            }
        }
        uint32_t now = now_ms();
        if (n > 0)
            tap_feed(TAP_RX, buf, (size_t)n);
        for (int i = 0; i < n; i++)
            if (proto_parse_byte(&parser, buf[i], now))
                handle(parser.type, parser.payload, parser.len);
    }
}

/* ---------------------------------------------------------------- time */
static int64_t days_from_civil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

static void send_time(void)
{
    time_t now = time(NULL);
    struct tm lt;
    localtime_r(&now, &lt);
    int64_t local = days_from_civil(lt.tm_year + 1900, (unsigned)lt.tm_mon + 1, (unsigned)lt.tm_mday) * 86400 +
                    lt.tm_hour * 3600 + lt.tm_min * 60 + lt.tm_sec;
    cmd_set_time c = {(uint32_t)local};
    if (request(CMD_SET_TIME, &c, sizeof c, 0, NULL, 0, NULL) == RES_OK)
        ESP_LOGI(TAG, "RTC set to local time");
}

/* ---------------------------------------------------------------- link task: ping, register poll, time */
static bool get_info(void)
{
    for (int i = 0; i < 4; i++) /* about 4 s: the AVR needs a moment after a reset */
        if (request(CMD_GET_INFO, NULL, 0, MSG_INFO, NULL, 0, NULL) == RES_OK)
            return true;
        else
            vTaskDelay(pdMS_TO_TICKS(700));
    return false;
}

static void set_fw_state(const char *s)
{
    snprintf(fw_state, sizeof fw_state, "%s", s);
    ESP_LOGI(TAG, "AVR firmware: %s", s);
}

/* the AVR must run exactly the embedded image: flash it if it is blank or runs another one (also an older one) */
static void check_firmware(void)
{
    bool answers = get_info();
    if (!embedded_ok) {
        set_fw_state(answers ? "no image built in, not checked" : "no image built in, AVR does not answer");
        return;
    }
    xSemaphoreTake(state_lock, portMAX_DELAY);
    uint16_t run = info.fw_crc;
    xSemaphoreGive(state_lock);
    if (answers && run == embedded_crc) {
        xSemaphoreTake(state_lock, portMAX_DELAY);
        bool fuses = info.state_flags & INFO_STORE_FUSES;
        xSemaphoreGive(state_lock);
        if (!fuses) {
            set_fw_state("matches");
            return;
        }
        /* right firmware, but it cannot store its settings: only the fuses. The AVR restarts; changes made since its
         * start are lost (INFO_DEFAULTS: the backup is restored). */
        flashing = true;
        updi_port p;
        bool changed = false;
        int r = updi_port_open(&p) ? updi_set_fuses(&p, &UPDI_AVR128DA48, &changed) : UPDI_ERR_LINK;
        updi_port_close();
        xSemaphoreTake(state_lock, portMAX_DELAY);
        have_info = false;
        xSemaphoreGive(state_lock);
        flashing = false;
        char b[64];
        snprintf(b, sizeof b, "matches, fuses %s", r ? updi_error(r) : changed ? "set" : "already set");
        set_fw_state(b);
        vTaskDelay(pdMS_TO_TICKS(500));
        get_info();
        return;
    }
    set_fw_state(answers ? "differs: flashing" : "AVR blank or not answering: flashing");
    flashing = true;
    int r = UPDI_ERR_LINK;
    for (int attempt = 0; attempt < 2 && r != UPDI_OK; attempt++) {
        updi_port p;
        if (!updi_port_open(&p))
            break;
        r = updi_flash(&p, &UPDI_AVR128DA48, &embedded);
        updi_port_close();
        ESP_LOGI(TAG, "UPDI attempt %d: %s", attempt + 1, updi_error(r));
    }
    xSemaphoreTake(state_lock, portMAX_DELAY);
    have_info = false; /* the next MSG_INFO counts as the first (INFO_DEFAULTS -> restore of the backup) */
    xSemaphoreGive(state_lock);
    flashing = false;
    if (r != UPDI_OK) {
        char b[64];
        snprintf(b, sizeof b, "flashing failed: %s", updi_error(r));
        set_fw_state(b);
        fw_failed = true;
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    if (!get_info()) {
        set_fw_state("flashed, but the AVR does not answer");
        fw_failed = true;
        return;
    }
    xSemaphoreTake(state_lock, portMAX_DELAY);
    run = info.fw_crc;
    xSemaphoreGive(state_lock);
    set_fw_state(run == embedded_crc ? "flashed, matches" : "flashed, but the CRC still differs");
}

static bool get_cfg(uint8_t id, int32_t *v);

static void link_task(void *arg)
{
    uint32_t last_ping = 0;
    int last_hour = -1;
    check_firmware();
    request(CMD_GET_STATUS, NULL, 0, 0, NULL, 0, NULL);
    for (;;) {
        uint32_t now = now_ms();
        cmd_p300_read rd = {0, P300_REGS};
        msg_p300_regs r;
        uint8_t n = 0;
        if (request(CMD_P300_READ, &rd, sizeof rd, MSG_P300_REGS, &r, sizeof r, &n) == RES_OK &&
            n >= 3 + P300_REGS && r.addr == 0 && r.n == P300_REGS) {
            xSemaphoreTake(state_lock, portMAX_DELAY);
            memcpy(regs, r.vals, P300_REGS);
            have_regs = true;
            xSemaphoreGive(state_lock);
        }
        if ((uint32_t)(now - last_ping) > 2000) {
            request(CMD_PING, NULL, 0, 0, NULL, 0, NULL);
            last_ping = now;
        }
        static uint32_t smap_ms;
        if (smap_stale || co2_drop || (uint32_t)(now - smap_ms) > 30000) {
            int32_t m, v, d, g, w, c[3];
            if (get_cfg(CFG_SENSOR_MAP, &m) && get_cfg(CFG_REMOTE_VIEW, &v) && get_cfg(CFG_DEMAND, &d) &&
                get_cfg(CFG_BYPASS_GOAL, &g) && get_cfg(CFG_BYPASS_DEW, &w) && get_cfg(CFG_PROF(1, PROF_CO2), &c[0]) &&
                get_cfg(CFG_PROF(2, PROF_CO2), &c[1]) && get_cfg(CFG_PROF(3, PROF_CO2), &c[2])) {
                xSemaphoreTake(state_lock, portMAX_DELAY);
                smap = m;
                rview = v;
                cfg_demand = d;
                cfg_bp_goal = g;
                cfg_bp_dew = w;
                memcpy(cfg_prof_co2, c, sizeof c);
                have_smap = true;
                xSemaphoreGive(state_lock);
                smap_stale = false;
            }
            int32_t b, p1, p3;
            if (get_cfg(CFG_BASE_FLOW, &b) && get_cfg(CFG_LEVEL1_PCT, &p1) && get_cfg(CFG_LEVEL3_PCT, &p3)) {
                xSemaphoreTake(state_lock, portMAX_DELAY);
                cfg_flow_l1 = b * p1 / 100;
                cfg_flow_l3 = b * p3 / 100;
                xSemaphoreGive(state_lock);
            }
            if (co2_drop) {
                co2_drop = false;
                cmd_demand_co2 c2 = {ext_co2};
                request(CMD_DEMAND_CO2, &c2, sizeof c2, 0, NULL, 0, NULL);
            }
            smap_ms = now;
        }
        if (gas_sync && have_info) { /* once; an older AVR firmware without CMD_GAS_STATE refuses it */
            gas_sync = false;
            static bool nvs_checked;
            if (!nvs_checked) {
                nvs_checked = true;
                gas_from_nvs();
            }
            int64_t up = esp_timer_get_time() / 1000000;
            int64_t age = gas_nvs ? (up <= GAS_NVS_UP_S ? up : GAS_MAX_AGE_S + 1) : (int64_t)time(NULL) - gas_keep.t;
            if (gas_keep.magic != GAS_MAGIC || gas_keep.crc != gas_crc() || !gas_keep.s.valid)
                snprintf(gas_note, sizeof gas_note, "none kept");
            else if (age < 0 || age > GAS_MAX_AGE_S)
                snprintf(gas_note, sizeof gas_note, "too old (%lld s)", (long long)age);
            else {
                msg_gas_state g = gas_keep.s;
                uint8_t r = request(CMD_GAS_STATE, &g, sizeof g, 0, NULL, 0, NULL);
                snprintf(gas_note, sizeof gas_note, "sent 0x%02x, age %lld s, result %u", g.valid, (long long)age, r);
            }
            ESP_LOGI(TAG, "VOC baselines: %s", gas_note);
        }
        if (resync && have_info) { /* see resync: also "none" (0xFFFF), so the AVR drops what the XIAO forgot */
            cmd_request_flow f = {ext_flow, 0};
            cmd_demand_co2 c2 = {ext_co2};
            if (request(CMD_SET_FLOW, &f, sizeof f, 0, NULL, 0, NULL) == RES_OK &&
                request(CMD_DEMAND_CO2, &c2, sizeof c2, 0, NULL, 0, NULL) == RES_OK) {
                resync = false;
                mqtt_state_changed(); /* Home Assistant sees the result at once (Zigbee: next attribute cycle) */
            }
        }
        if (net_time_valid()) {
            time_t t = time(NULL);
            struct tm lt;
            localtime_r(&t, &lt);
            if (lt.tm_hour != last_hour) { /* first sync and every hour (also after DST changes) */
                send_time();
                last_hour = lt.tm_hour;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* a tap session begins (tap.h): the AVR sends all current values, so the log starts complete */
static void tap_connected(void) { request(CMD_GET_STATUS, NULL, 0, 0, NULL, 0, NULL); }

static void avr_start(void)
{
    embedded_init();
    state_lock = xSemaphoreCreateMutex();
    tx_lock = xSemaphoreCreateMutex();
    req_lock = xSemaphoreCreateMutex();
    req_done = xSemaphoreCreateBinary();
    const uart_config_t cfg = {
        .baud_rate = 1000000,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_AVR, 2048, 1024, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_AVR, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_AVR, CONFIG_P300_AVR_TX_GPIO, CONFIG_P300_AVR_RX_GPIO, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE));
    tap_init(tap_connected);
    xTaskCreate(rx_task, "avr_rx", 4096, NULL, configMAX_PRIORITIES - 2, NULL);
    xTaskCreate(link_task, "avr_link", 4096, NULL, 4, NULL);
}


static char backup_err[40] = ""; /* why the last unit part of a backup failed (shown in /api/info) */

static size_t avr_avr_fw_json(char *buf, size_t max)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    bool hi = have_info;
    uint16_t run = info.fw_crc;
    char ver[40] = "null"; /* running AVR firmware: version, git commit, "+" = uncommitted changes */
    if (hi)
        snprintf(ver, sizeof ver, "\"%u.%u.%u%s%08lx%s\"", info.fw_major, info.fw_minor, info.fw_patch,
                 info.fw_build ? "-" : "", (unsigned long)info.fw_build, info.fw_dirty ? "+" : "");
    if (hi && !info.fw_build) /* no commit known: version only */
        snprintf(ver, sizeof ver, "\"%u.%u.%u\"", info.fw_major, info.fw_minor, info.fw_patch);
    xSemaphoreGive(state_lock);
    char e[8] = "null", r[8] = "null";
    if (embedded_ok)
        snprintf(e, sizeof e, "%u", embedded_crc);
    if (hi)
        snprintf(r, sizeof r, "%u", run);
    char kept[48];
    if (gas_keep.magic != GAS_MAGIC || gas_keep.crc != gas_crc())
        snprintf(kept, sizeof kept, "none (received %lu)", (unsigned long)gas_rx);
    else
        snprintf(kept, sizeof kept, "ports 0x%02x, %lld s old (received %lu)", gas_keep.s.valid,
                 (long long)((int64_t)time(NULL) - gas_keep.t), (unsigned long)gas_rx);
    int n = snprintf(buf, max,
                     "\"avr_fw\":{\"version\":%s,\"embedded_crc\":%s,\"running_crc\":%s,\"match\":%s,\"state\":\"%s\"},\"backup_error\":\"%s\",\"voc_restore\":\"%s\",\"voc_kept\":\"%s\"",
                     ver, e, r, embedded_ok && hi && run == embedded_crc ? "true" : "false", fw_state, backup_err, gas_note, kept);
    return n > 0 && (size_t)n < max ? (size_t)n : 0;
}

/* ---------------------------------------------------------------- device API */
static bool online(void) { return !flashing && last_rx_ms && (uint32_t)(now_ms() - last_rx_ms) < 5000; }

static bool avr_get_status(device_status *s)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    device_status_from_regs(have_regs ? regs : NULL, s);
    s->online = online();
    if (have_temps) /* 0.01 degC from the AVR instead of the whole degrees of the register model */
        for (int i = 0; i < 4; i++)
            s->t_c10[i] = s->t_ntc_c10[i] = temps.t[i] == PROTO_INVALID_I16 ? DEV_T_UNKNOWN : (int16_t)(temps.t[i] / 10);
    for (int i = 0; i < 4 && have_smap; i++) /* measuring point from the SHT45 at its place (CFG_SENSOR_MAP) */
        if (smap & SMAP_SHT_BIT(i))
            for (int p = 0; p < NODE_PORTS; p++) {
                const typeof(node[0][0]) *n = &node[p][NODE_SHT45 - 1];
                if (SMAP_LOC(smap, p) == i + 1 && n->ms && (uint32_t)(now_ms() - n->ms) < 10000) {
                    node_sht45 v;
                    memcpy(&v, n->d, sizeof v);
                    s->t_c10[i] = (int16_t)(v.t / 10);
                    break;
                }
            }
    s->mcu_avr_c10 = have_ana && ana.mcu_c10 != PROTO_INVALID_I16 ? ana.mcu_c10 : DEV_T_UNKNOWN;
    s->have_demand = have_smap;
    s->demand_mode = cfg_demand != 0;
    s->bypass_goal = (uint8_t)cfg_bp_goal;
    s->bypass_dew = cfg_bp_dew != 0;
    s->flow_l1 = (uint16_t)cfg_flow_l1;
    s->flow_l3 = (uint16_t)cfg_flow_l3;
    s->ext_flow = ext_flow;
    s->kindle = have_status && (st.remote_flags & REMOTE_KINDLE);
    s->ext_co2 = ext_co2;
    s->demand_on = dem_ms && (uint32_t)(now_ms() - dem_ms) < 30000 && (dem.flags & DEMAND_F_ACTIVE);
    if (s->demand_on) {
        s->demand = dem;
        s->co2_target = ext_co2 != 0xFFFF ? ext_co2 : (uint16_t)cfg_prof_co2[dem.level - 1];
    } else {
        s->co2_target = ext_co2 != 0xFFFF ? ext_co2 : (uint16_t)cfg_prof_co2[1];
    }
    s->ram_avr_free = have_ana ? ana.ram_free : 0;
    s->avr_uptime_s = have_info ? info.uptime_s + (now_ms() - info_ms) / 1000u : 0;
    if (have_fans) {
        s->rpm_exhaust = fans.rpm_exhaust;
        s->rpm_supply = fans.rpm_supply;
        s->flow_exhaust = fans.flow_exhaust;
        s->flow_supply = fans.flow_supply;
    }
    if (have_status) {
        s->level = p300_user_level(st.p300_level);
        s->program = st.program;
        s->summer = (st.remote_flags & REMOTE_SUMMER) != 0;
        s->sos = (st.remote_flags & REMOTE_SOS) != 0;
        /* error number as on the remote control: the fault codes 1-8 are the original error numbers (protocol.h),
         * except 6 (here the filter warning, original Error 06 = frost); the most serious one is shown */
        static const uint8_t ORDER[] = {FAULT_SUPPLY_COLD, FAULT_FAN, FAULT_PRESSURE_SENSOR, FAULT_TEMP_SENSOR,
                                        FAULT_ICING, FAULT_PRESSURE_UNREACHABLE, FAULT_UNCALIBRATED};
        bool cal = st.state == STATE_CALIBRATION;
        s->error_code = 0;
        for (size_t i = 0; i < sizeof ORDER && !cal; i++)
            if (st.faults & FAULT_BIT(ORDER[i])) {
                s->error_code = ORDER[i];
                break;
            }
        s->cal_state = cal ? DEV_CAL_RUNNING : st.cal_status == CAL_OK ? DEV_CAL_OK
                                            : st.cal_status == CAL_FAILED ? DEV_CAL_FAILED : DEV_CAL_NONE;
        s->cal_step = cal && have_calmsg ? calmsg.step : 0;
        s->cal_point = cal && have_calmsg ? calmsg.point : 0;
    }
    if (have_info) {
        s->hours = info.operating_h;
        s->service_left_h = info.service_left_h;
    }
    if (co2_ms && (uint32_t)(now_ms() - co2_ms) < 30000) { /* the AVR sends every 5 s while a sensor measures */
        s->co2_valid = true;
        s->co2_ppm = co2.ppm;
        s->co2_raw = co2.raw_ppm;
        s->co2_offset = (co2.flags & CO2_FLAG_CORRECTED) ? co2.offset : 0;
        s->co2_baseline = co2.baseline == 0xFFFF ? 0 : co2.baseline;
        s->co2_days = co2.days;
        s->co2_source_dlh = co2.source_dlh;
        s->co2_frc = co2.frc_phase;
    }
    if (have_status) {
        s->ctrl_active = st.ctrl_active;
        s->ctrl_disabled = st.ctrl_disabled;
        s->ctrl_funcs = st.ctrl_funcs;
        s->auto_flow = st.auto_flow;
    }
    bool valid = have_regs;
    xSemaphoreGive(state_lock);
    return valid;
}

static bool avr_write_regs(uint16_t a, const uint8_t *v, uint8_t n)
{
    if (!n || n > 120 || (a <= P300_REG_VARIANT && a + n > P300_REG_VARIANT) ||
        (a <= P300_REG_SERVICE_TEST && a + n > P300_REG_SERVICE_TEST))
        return false; /* the AVR refuses them too; checked here so the API answers clearly */
    cmd_p300_write c;
    c.addr = a;
    c.n = n;
    memcpy(c.vals, v, n);
    return request(CMD_P300_WRITE, &c, (uint8_t)(3 + n), 0, NULL, 0, NULL) == RES_OK;
}

static bool avr_set_level(uint8_t user)
{
    uint8_t v = p300_reg_level(user);
    return v != 0xFF && avr_write_regs(P300_REG_LEVEL, &v, 1);
}

static int16_t avr_read_reg(uint16_t a)
{
    if (a < P300_REGS) {
        xSemaphoreTake(state_lock, portMAX_DELAY);
        int16_t v = have_regs ? regs[a] : -1;
        xSemaphoreGive(state_lock);
        return v;
    }
    cmd_p300_read rd = {a, 1};
    msg_p300_regs r;
    uint8_t n = 0;
    return request(CMD_P300_READ, &rd, sizeof rd, MSG_P300_REGS, &r, sizeof r, &n) == RES_OK && n >= 4 ? r.vals[0] : -1;
}

static uint16_t avr_settings_crc(bool *valid)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    *valid = have_status;
    uint16_t c = st.settings_crc;
    xSemaphoreGive(state_lock);
    return c;
}

static bool avr_busy(void)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    bool b = have_status && st.state == STATE_CALIBRATION;
    xSemaphoreGive(state_lock);
    return b;
}

static int avr_cal_result(void)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    int r = !have_status ? -1 : st.cal_status == CAL_OK ? 1 : st.cal_status == CAL_FAILED ? 0 : -1;
    xSemaphoreGive(state_lock);
    return r;
}

static bool get_cfg(uint8_t id, int32_t *v)
{
    cmd_get_config c = {id};
    msg_config m;
    uint8_t n = 0;
    if (request(CMD_GET_CONFIG, &c, sizeof c, MSG_CONFIG, &m, sizeof m, &n) != RES_OK || n < sizeof m || m.id != id)
        return false;
    *v = m.value;
    return true;
}

static bool avr_weekly_calibration(int *wday, int *hour)
{
    int32_t on, d, h;
    if (!get_cfg(CFG_WEEKLY_CAL, &on) || !on || !get_cfg(CFG_WEEKLY_CAL_DAY, &d) || !get_cfg(CFG_WEEKLY_CAL_HOUR, &h))
        return false;
    *wday = (int)d;
    *hour = (int)h;
    return true;
}

/* ---------------------------------------------------------------- backup */
static bool read_config(int32_t *vals, uint8_t *total)
{
    uint8_t first = 0;
    *total = 0;
    do {
        cmd_get_config_all c = {first};
        msg_config_all m;
        uint8_t n = 0;
        if (request(CMD_GET_CONFIG_ALL, &c, sizeof c, MSG_CONFIG_ALL, &m, sizeof m, &n) != RES_OK || n < 5 ||
            m.first != first || m.total > 128 || m.first + m.count > m.total || !m.count)
            return false;
        memcpy(vals + first, m.value, (size_t)m.count * 4u);
        *total = m.total;
        first = (uint8_t)(first + m.count);
    } while (first < *total);
    return true;
}

static size_t avr_backup_json(char *buf, size_t max)
{
    int32_t cfg[128];
    uint8_t total;
    if (!online()) {
        snprintf(backup_err, sizeof backup_err, "offline");
        return 0;
    }
    if (!read_config(cfg, &total)) {
        snprintf(backup_err, sizeof backup_err, "config");
        return 0;
    }
    uint8_t prog[SCHEDULE_ENTRIES * 6];
    for (uint8_t i = 0; i < SCHEDULE_ENTRIES; i++) {
        cmd_schedule_index c = {i};
        program_entry e;
        uint8_t n = 0;
        uint8_t r = request(CMD_GET_SCHEDULE, &c, sizeof c, MSG_SCHEDULE, &e, sizeof e, &n);
        if (r != RES_OK || n < sizeof e) {
            snprintf(backup_err, sizeof backup_err, "schedule %u: result %u, %u bytes", i, r, n);
            return 0;
        }
        memcpy(prog + i * 6, &e.level, 6);
    }
    msg_cal_data cal;
    uint8_t n = 0;
    bool cal_ok = request(CMD_GET_CAL_DATA, NULL, 0, MSG_CAL_DATA, &cal, sizeof cal, &n) == RES_OK && n >= sizeof cal;
    char ph[2 * sizeof prog + 1], ch[2 * sizeof cal + 1];
    hex_str(ph, prog, sizeof prog);
    if (cal_ok)
        hex_str(ch, (const uint8_t *)&cal, sizeof cal);
    xSemaphoreTake(state_lock, portMAX_DELAY);
    uint32_t hours = info.operating_h;
    uint16_t svc = info.service_left_h;
    xSemaphoreGive(state_lock);
    size_t o = (size_t)snprintf(buf, max, "\"avr\":{\"config\":[");
    for (uint8_t i = 0; i < total && o < max; i++)
        o += (size_t)snprintf(buf + o, max - o, "%s%ld", i ? "," : "", (long)cfg[i]);
    if (o < max)
        o += (size_t)snprintf(buf + o, max - o, "],\"programs\":\"%s\",\"hours\":%lu,\"service_left_h\":%u%s%s%s}", ph,
                              (unsigned long)hours, svc, cal_ok ? ",\"cal\":\"" : "", cal_ok ? ch : "", cal_ok ? "\"" : "");
    uint8_t r48[P300_REGS], p120[P300_PROG_BYTES];
    bool pok;
    if (o < max && store_load_original(r48, p120, &pok)) {
        char rh[2 * P300_REGS + 1], prh[2 * P300_PROG_BYTES + 1];
        hex_str(rh, r48, sizeof r48);
        if (pok)
            hex_str(prh, p120, sizeof p120);
        o += (size_t)snprintf(buf + o, max - o, ",\"original\":{\"regs\":\"%s\",\"programs\":%s%s%s}", rh,
                              pok ? "\"" : "", pok ? prh : "null", pok ? "\"" : "");
    }
    if (o >= max)
        snprintf(backup_err, sizeof backup_err, "too large (%u)", (unsigned)max);
    else
        backup_err[0] = 0;
    return o < max ? o : 0;
}

/* ---------------------------------------------------------------- restore */
static bool set_cfg(uint8_t id, int32_t v)
{
    cmd_set_config c = {id, v};
    /* bypass T max / T min may leave the limits of the original (user 10.12.2026); the AVR keeps to the original
     * ones while it has no dew point, and warns (FAULT_BYPASS_OVERRIDE) */
    bool force = id == CFG_BYPASS_TMAX || id == CFG_BYPASS_TMIN;
    uint8_t r = request(force ? CMD_SET_CONFIG_FORCE : CMD_SET_CONFIG, &c, sizeof c, 0, NULL, 0, NULL);
    if (r != RES_OK)
        ESP_LOGW(TAG, "config %u = %ld refused (%u)", id, (long)v, r);
    return r == RES_OK;
}

static bool set_programs(const uint8_t *prog)
{
    for (uint8_t i = 0; i < SCHEDULE_ENTRIES; i++) {
        program_entry e;
        e.index = i;
        memcpy(&e.level, prog + i * 6, 6);
        if (request(CMD_SET_SCHEDULE, &e, sizeof e, 0, NULL, 0, NULL) != RES_OK)
            return false;
    }
    return true;
}

static void start_calibration(uint8_t kind)
{
    cmd_start_calibration sc = {kind};
    request(CMD_START_CALIBRATION, &sc, sizeof sc, 0, NULL, 0, NULL);
}

static const char *restore_avr(const cJSON *avr, unsigned flags)
{
    const cJSON *cfg = cJSON_GetObjectItemCaseSensitive(avr, "config");
    if (!cJSON_IsArray(cfg))
        return "avr.config missing";
    int i = 0;
    const cJSON *v;
    cJSON_ArrayForEach(v, cfg)
    {
        if (i >= CFG_COUNT)
            break; /* backup of a newer firmware with more settings */
        if (cJSON_IsNumber(v))
            set_cfg((uint8_t)i, (int32_t)v->valuedouble);
        i++;
    }
    const cJSON *prog = cJSON_GetObjectItemCaseSensitive(avr, "programs");
    uint8_t p[SCHEDULE_ENTRIES * 6];
    if (cJSON_IsString(prog) && hex_parse(prog->valuestring, p, sizeof p) == (int)sizeof p && !set_programs(p))
        return "programs refused";
    const cJSON *cal = cJSON_GetObjectItemCaseSensitive(avr, "cal");
    msg_cal_data cd;
    bool cal_ok = !(flags & RESTORE_SKIP_CAL) && cJSON_IsString(cal) &&
                  hex_parse(cal->valuestring, (uint8_t *)&cd, sizeof cd) == (int)sizeof cd &&
                  request(CMD_SET_CAL_DATA, &cd, sizeof cd, 0, NULL, 0, NULL) == RES_OK; /* filter reference */
    if (!cal_ok) { /* skipped or not in the backup: the calibration data still in the AVR (EEPROM) count */
        xSemaphoreTake(state_lock, portMAX_DELAY);
        cal_ok = have_status && st.cal_status == CAL_OK;
        xSemaphoreGive(state_lock);
    }
    const cJSON *h = cJSON_GetObjectItemCaseSensitive(avr, "hours");
    const cJSON *s = cJSON_GetObjectItemCaseSensitive(avr, "service_left_h");
    if (cJSON_IsNumber(h)) {
        cmd_set_hours c = {(uint32_t)h->valuedouble, cJSON_IsNumber(s) ? (uint16_t)s->valueint : 0xFFFF};
        request(CMD_SET_HOURS, &c, sizeof c, 0, NULL, 0, NULL);
    }
    /* new speeds for the restored flows: with calibration data a regular calibration (keeps the filter reference),
     * otherwise an initial one */
    if (!(flags & RESTORE_NO_CAL_START))
        start_calibration(cal_ok ? CAL_KIND_REGULAR : CAL_KIND_INITIAL);
    return NULL;
}

static const char *restore_original(const uint8_t *r, uint8_t *prog, bool prog_ok, unsigned flags)
{
    p300_import im;
    p300_import_regs(r, &im);
    /* keep the raw data: later backups made on this board still carry the "original" section (way back) */
    store_save_original(0, r, P300_REGS);
    if (prog_ok)
        store_save_original(1, prog, P300_PROG_BYTES);
    for (uint8_t i = 0; i < im.n_cfg; i++)
        set_cfg(im.cfg[i].id, im.cfg[i].value);
    if (prog_ok && p300_import_programs(prog))
        set_programs(prog);
    if (im.bits & (MIGR_HOURS | MIGR_SERVICE)) {
        xSemaphoreTake(state_lock, portMAX_DELAY);
        uint32_t cur = info.operating_h;
        xSemaphoreGive(state_lock);
        /* the 16-bit counter of the original plus its overflows (settings, gateway mode); never lower the AVR */
        uint32_t orig = (uint32_t)im.hours + 65536u * settings()->hours_wraps;
        uint32_t hrs = (im.bits & MIGR_HOURS) && orig > cur ? orig : cur;
        cmd_set_hours c = {hrs, (im.bits & MIGR_SERVICE) ? im.service_left_h : 0xFFFF};
        request(CMD_SET_HOURS, &c, sizeof c, 0, NULL, 0, NULL);
    }
    if (!(flags & RESTORE_NO_CAL_START))
        start_calibration(CAL_KIND_INITIAL);
    return NULL;
}

static const char *avr_restore(const cJSON *root, unsigned flags)
{
    if (!online())
        return "AVR does not answer";
    const cJSON *avr = cJSON_GetObjectItemCaseSensitive(root, "avr");
    if (cJSON_IsObject(avr))
        return restore_avr(avr, flags);
    const cJSON *orig = cJSON_GetObjectItemCaseSensitive(root, "original");
    const cJSON *r = cJSON_GetObjectItemCaseSensitive(orig, "regs");
    const cJSON *p = cJSON_GetObjectItemCaseSensitive(orig, "programs");
    uint8_t regs48[P300_REGS], prog[P300_PROG_BYTES];
    if (cJSON_IsString(r) && hex_parse(r->valuestring, regs48, sizeof regs48) == P300_REGS) {
        bool pok = cJSON_IsString(p) && hex_parse(p->valuestring, prog, sizeof prog) == P300_PROG_BYTES;
        return restore_original(regs48, prog, pok, flags);
    }
    return NULL; /* nothing for the unit in this backup */
}

/* new or erased AVR: restore the latest backup version */
static void restore_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(3000)); /* let the link settle */
    uint32_t seq = store_latest();
    size_t len;
    char *b = seq ? store_read(seq, &len) : NULL;
    if (b) {
        cJSON *root = cJSON_ParseWithLength(b, len);
        const char *err = root ? avr_restore(root, 0) : "backup unreadable";
        ESP_LOGW(TAG, "AVR reported defaults: restore of backup %lu: %s", (unsigned long)seq, err ? err : "done");
        bool orig = root && !cJSON_IsObject(cJSON_GetObjectItemCaseSensitive(root, "avr")) &&
                    cJSON_IsObject(cJSON_GetObjectItemCaseSensitive(root, "original"));
        if (err)
            snprintf(restore_state, sizeof restore_state, "failed: %.60s", err);
        else
            snprintf(restore_state, sizeof restore_state, "%s", orig ? "original" : "backup");
        cJSON_Delete(root);
        free(b);
    }
    restoring = false;
    vTaskDelete(NULL);
}

/* LED (led.h): 0 nothing to show, 1 flashing or restoring, 2 failed, 3 restore done */
int avr_led_state(void)
{
    if (flashing || restoring)
        return 1;
    if (fw_failed || !strncmp(restore_state, "failed", 6))
        return 2;
    return !strcmp(restore_state, "original") || !strcmp(restore_state, "backup") ? 3 : 0;
}

static uint32_t avr_faults(void)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    uint32_t f = have_status ? st.faults & ~FAULT_WARNINGS : 0;
    xSemaphoreGive(state_lock);
    return f;
}

/* ---------------------------------------------------------------- setup assistant */
static const struct {
    const char *key;
    uint8_t id;
    int16_t div; /* JSON value = config value / div (temperatures: 0.1 degC -> degC) */
    uint8_t bit; /* != 0: switch 0/1 of this bit of the value (CFG_CTRL_FUNCS) */
} UNIT[] = {
    {"variant", CFG_VARIANT, 1, 0},          {"base_flow", CFG_BASE_FLOW, 1, 0},
    {"level1_pct", CFG_LEVEL1_PCT, 1, 0},    {"level3_pct", CFG_LEVEL3_PCT, 1, 0},
    {"supply_ratio_pct", CFG_SUPPLY_RATIO_PCT, 1, 0},
    {"bypass_enabled", CFG_BYPASS_ENABLED, 1, 0},
    {"bypass_tmax", CFG_BYPASS_TMAX, 10, 0}, {"bypass_tmin", CFG_BYPASS_TMIN, 10, 0},
    {"bypass_runtime_s", CFG_BYPASS_RUNTIME_S, 1, 0}, /* motor run time per move, 5-300 s */
    {"fireplace", CFG_FIREPLACE, 1, 0},      {"heater", CFG_HEATER_ENABLED, 1, 0},
    {"pressure_source", CFG_PRESSURE_SOURCE, 1, 0},
    {"weekly_cal", CFG_WEEKLY_CAL, 1, 0},    {"radio_addr", CFG_RADIO_ADDR, 1, 0},
    {"weekly_cal_day", CFG_WEEKLY_CAL_DAY, 1, 0}, {"weekly_cal_hour", CFG_WEEKLY_CAL_HOUR, 1, 0},
    {"co2_baseline", CFG_CTRL_FUNCS, 1, CTRL_F_BASELINE}, /* software baseline correction of the CO2 value */
    {"co2_outdoor", CFG_CO2_OUTDOOR, 1, 0},  {"co2_port", CFG_CO2_PORT, 1, 0},
    /* demand mode and profiles of level 1-3 (10.12.2026, replace night mode, CO2 day/night limits, pre-ventilation) */
    {"demand", CFG_DEMAND, 1, 0},
#define PROF_KEYS(l)                                                                                                \
    {"p" #l "_flow_min", CFG_PROF(l, PROF_FLOW_MIN), 1, 0}, {"p" #l "_flow_max", CFG_PROF(l, PROF_FLOW_MAX), 1, 0},   \
    {"p" #l "_co2", CFG_PROF(l, PROF_CO2), 1, 0}, {"p" #l "_rh_max", CFG_PROF(l, PROF_RH_MAX), 1, 0},                 \
    {"p" #l "_rh_min", CFG_PROF(l, PROF_RH_MIN), 1, 0}, {"p" #l "_voc", CFG_PROF(l, PROF_VOC), 1, 0},                 \
    {"p" #l "_nox", CFG_PROF(l, PROF_NOX), 1, 0}
    PROF_KEYS(1), PROF_KEYS(2), PROF_KEYS(3),
#undef PROF_KEYS
    {"hx_type", CFG_HX_TYPE, 1, 0},          {"bypass_goal", CFG_BYPASS_GOAL, 1, 0},  {"bypass_dew", CFG_BYPASS_DEW, 1, 0},
    {"bypass_dew_margin", CFG_BYPASS_DEW_MARGIN, 10, 0},
    {"demand_pa_max", CFG_DEMAND_PA_MAX, 10, 0},
    {"demand_curve", CFG_DEMAND_CURVE, 1, 0},
    {"smoke_voc", CFG_SMOKE_VOC, 1, 0},      {"smoke_co2", CFG_SMOKE_CO2, 1, 0}, /* smoke protection (19.12.2026) */
    {"startup_delay_s", CFG_STARTUP_DELAY_S, 1, 0}, /* fans off after power-up, 2-600 s */
    {"sensor_map", CFG_SENSOR_MAP, 1, 0},    {"remote_view", CFG_REMOTE_VIEW, 1, 0}, /* sensor page (10.12.2026) */
    {"j8_aq_mode", CFG_J8_AQ_MODE, 1, 0},    {"j8_rh_mode", CFG_J8_RH_MODE, 1, 0},   /* J8 pin 2 / 4 (12.12.2026) */
    {"j8_aq_full", CFG_J8_AQ_FULL, 1, 0},    {"j8_rh_full", CFG_J8_RH_FULL, 1, 0},
};
#define N_UNIT (sizeof UNIT / sizeof UNIT[0])

static size_t avr_setup_json(char *buf, size_t max)
{
    bool on = online();
    if (on)
        request(CMD_GET_INFO, NULL, 0, MSG_INFO, NULL, 0, NULL); /* fresh hardware flags */
    xSemaphoreTake(state_lock, portMAX_DELAY);
    uint8_t hw = have_info ? info.hw_flags : 0;
    msg_node_presence pr = presence;
    bool hp = have_presence;
    int cal = !have_status ? -1 : st.cal_status == CAL_OK ? 1 : st.cal_status == CAL_FAILED ? 0 : -1;
    xSemaphoreGive(state_lock);
#define B(x) ((x) ? "true" : "false")
    size_t o = (size_t)snprintf(buf, max,
                                "\"avr_online\":%s,\"defaults\":%s,\"restore\":\"%s\",\"cal\":%d,"
                                "\"hw\":{\"sdp_exhaust\":%s,\"sdp_supply\":%s,\"j7\":%s,\"tca\":%s,\"rtc\":%s},\"ports\":",
                                B(on), B(started_with_defaults), restore_state, cal, B(hw & HW_SDP_EXHAUST),
                                B(hw & HW_SDP_SUPPLY), B(hw & HW_J7_PRESENT), B(hw & HW_TCA), B(hw & HW_RTC));
#undef B
    if (o >= max)
        return 0;
    if (hp) {
        o += (size_t)snprintf(buf + o, max - o, "[");
        for (int i = 0; i < NODE_PORTS && o < max; i++)
            o += (size_t)snprintf(buf + o, max - o, "%s%u", i ? "," : "", pr.kinds[i]);
        if (o < max)
            o += (size_t)snprintf(buf + o, max - o, "]");
    } else {
        o += (size_t)snprintf(buf + o, max - o, "null");
    }
    if (o < max)
        o += (size_t)snprintf(buf + o, max - o, ",\"unit\":{");
    bool first = true;
    for (size_t i = 0; on && i < N_UNIT && o < max; i++) {
        int32_t v;
        if (!get_cfg(UNIT[i].id, &v))
            continue;
        if (UNIT[i].bit)
            v = (v & UNIT[i].bit) ? 1 : 0;
        o += (size_t)snprintf(buf + o, max - o, "%s\"%s\":%ld", first ? "" : ",", UNIT[i].key, (long)(v / UNIT[i].div));
        first = false;
    }
    if (o < max)
        o += (size_t)snprintf(buf + o, max - o, "}");
    return o < max ? o : 0;
}

static const char *avr_setup_apply(const cJSON *o)
{
    if (!online())
        return "AVR does not answer";
    if (cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "rescan")))
        request(CMD_RESCAN_NODES, NULL, 0, 0, NULL, 0, NULL);
    const cJSON *unit = cJSON_GetObjectItemCaseSensitive(o, "unit");
    static char err[64];
    if (cJSON_IsObject(unit))
        for (size_t i = 0; i < N_UNIT; i++) {
            const cJSON *v = cJSON_GetObjectItemCaseSensitive(unit, UNIT[i].key);
            if (!cJSON_IsNumber(v) && !cJSON_IsBool(v))
                continue;
            double d = cJSON_IsBool(v) ? (cJSON_IsTrue(v) ? 1 : 0) : v->valuedouble;
            int32_t val = (int32_t)(d * UNIT[i].div + (d < 0 ? -0.5 : 0.5));
            if (UNIT[i].bit) {
                int32_t cur;
                if (!get_cfg(UNIT[i].id, &cur))
                    return "AVR does not answer";
                val = val ? (cur | UNIT[i].bit) : (cur & ~(int32_t)UNIT[i].bit);
            }
            if (!set_cfg(UNIT[i].id, val)) {
                snprintf(err, sizeof err, "%s: value not accepted by the unit", UNIT[i].key);
                return err;
            }
        }
    /* operating hours, e.g. taken over from the original after a board change: {"hours":n,"service_left_h":n} */
    const cJSON *h = cJSON_GetObjectItemCaseSensitive(o, "hours");
    if (cJSON_IsNumber(h) && h->valuedouble >= 0 && h->valuedouble < 4e9) {
        const cJSON *sv = cJSON_GetObjectItemCaseSensitive(o, "service_left_h");
        cmd_set_hours c = {(uint32_t)h->valuedouble,
                           cJSON_IsNumber(sv) && sv->valueint >= 0 && sv->valueint < 0xFFFF ? (uint16_t)sv->valueint : 0xFFFF};
        if (request(CMD_SET_HOURS, &c, sizeof c, 0, NULL, 0, NULL) != RES_OK)
            return "operating hours not accepted by the unit";
    }
    bool regular = cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "calibrate_regular"));
    if (regular || cJSON_IsTrue(cJSON_GetObjectItemCaseSensitive(o, "calibrate"))) {
        cmd_start_calibration sc = {regular ? CAL_KIND_REGULAR : CAL_KIND_INITIAL};
        if (request(CMD_START_CALIBRATION, &sc, sizeof sc, 0, NULL, 0, NULL) != RES_OK)
            return "calibration not possible now (pressure sensors, temperatures?)";
    }
    smap_stale = true; /* sensor_map / remote_view may have changed */
    return NULL;
}

static bool avr_co2_cmd(uint8_t cmd, uint16_t a, uint16_t b)
{
    if (!online())
        return false;
    if (cmd == CMD_CO2_FRC) {
        cmd_co2_frc c = {b ? (uint8_t)(b - 1u) : 0xFF, a};
        return request(cmd, &c, sizeof c, 0, NULL, 0, NULL) == RES_OK;
    }
    if (cmd == CMD_KINDLE) {
        uint8_t c = a ? 1 : 0;
        bool ok = request(cmd, &c, 1, 0, NULL, 0, NULL) == RES_OK;
        if (ok) { /* show it at once, before the next status */
            xSemaphoreTake(state_lock, portMAX_DELAY);
            st.remote_flags = (uint8_t)(a ? st.remote_flags | REMOTE_KINDLE : st.remote_flags & ~REMOTE_KINDLE);
            xSemaphoreGive(state_lock);
        }
        return ok;
    }
    if (cmd == CMD_CTRL_DISABLE) {
        cmd_ctrl_disable c = {(uint8_t)a};
        return request(cmd, &c, sizeof c, 0, NULL, 0, NULL) == RES_OK;
    }
    if (cmd == CMD_SET_CONFIG) {
        int32_t cur;
        if (!a || (a & ~CTRL_F_ALL) || !get_cfg(CFG_CTRL_FUNCS, &cur))
            return false;
        return set_cfg(CFG_CTRL_FUNCS, b ? (cur | a) : (cur & ~(int32_t)a));
    }
    if (cmd == CMD_REQUEST_FLOW) {
        cmd_request_flow c = {a, b};
        return request(cmd, &c, sizeof c, 0, NULL, 0, NULL) == RES_OK;
    }
    if (cmd == CMD_SET_FLOW) {
        cmd_request_flow c = {a, 0};
        bool ok = request(cmd, &c, sizeof c, 0, NULL, 0, NULL) == RES_OK;
        if (ok)
            ext_flow = a;
        return ok;
    }
    if (cmd == CMD_DEMAND_CO2) {
        cmd_demand_co2 c = {a};
        bool ok = request(cmd, &c, sizeof c, 0, NULL, 0, NULL) == RES_OK;
        if (ok) {
            ext_co2 = a;
            co2_set_level = st.p300_level;
            co2_set_prog = st.program;
        }
        return ok;
    }
    return request(cmd, NULL, 0, 0, NULL, 0, NULL) == RES_OK;
}

/* ---------------------------------------------------------------- sensor view and fan test */
static const char *mv_text(char *b, size_t n, const char *fmt, uint16_t a, uint16_t z)
{
    snprintf(b, n, fmt, a / 1000u, a % 1000u, z / 1000u, z % 1000u);
    return b;
}

static size_t avr_sensors_json(char *buf, size_t max)
{
    static const char *TN[4] = {"Außenluft T1", "Zuluft T2", "Abluft T3", "Fortluft T4"};
    static const char *PORT[NODE_PORTS] = {"J30", "J31", "J32", "J33", "J34"};
    bool on = online();
    xSemaphoreTake(state_lock, portMAX_DELAY);
    msg_temps t = temps;
    msg_fans f = fans;
    msg_pressure pr = pres;
    msg_analog an = ana;
    msg_status s = st;
    msg_co2 c = co2;
    bool ht = have_temps, hf = have_fans, hs = have_status, ha = have_ana;
    bool hp = pres_ms && (uint32_t)(now_ms() - pres_ms) < 10000;
    bool hc = co2_ms && (uint32_t)(now_ms() - co2_ms) < 30000;
    uint8_t hw = have_info ? info.hw_flags : 0;
    typeof(node) nd;
    memcpy(nd, node, sizeof nd);
    uint32_t closed = manual_closed_ms;
    int32_t closed_mpa = manual_closed_mpa;
    xSemaphoreGive(state_lock);
    char info_txt[80];
    sens_buf sb;
    sens_begin(&sb, buf, max);
    for (int i = 0; i < 4; i++) {
        if (!on || !ht)
            sens_add(&sb, TN[i], "wait", "", "–");
        else if (t.t[i] == PROTO_INVALID_I16)
            sens_add(&sb, TN[i], "fault", "Fühler offen oder kurzgeschlossen", "–");
        else
            sens_add(&sb, TN[i], "ok", "", "%.1f °C", t.t[i] / 100.0);
    }
    sens_add_heat_recovery(&sb);
    /* pressure: source in use, then every sensor found */
    static const char *SRC[3] = {"keine", "SDP810 (J20)", "alte Platine (J7)"};
    if (on && hp)
        sens_add(&sb, "Druckquelle", pr.source == PSRC_NONE ? "fault" : "ok", "für die Kalibrierung verwendet",
                 "%s", SRC[pr.source < 3 ? pr.source : 0]);
    /* the web UI finds these by the last word (Abluft / Zuluft) for the overview */
    static const char *SDPN[2] = {"SDP810 Abluft", "SDP810 Zuluft"};
    for (int i = 0; i < 2; i++) {
        if (!(hw & (i ? HW_SDP_SUPPLY : HW_SDP_EXHAUST)))
            continue;
        int32_t v = i ? pr.sdp_supply : pr.sdp_exhaust;
        if (!hp || v == PROTO_INVALID_I32)
            sens_add(&sb, SDPN[i], hp ? "fault" : "wait", hp ? "kein Messwert" : "", "–");
        else
            sens_add(&sb, SDPN[i], "ok", "", "%.1f Pa", v / 1000.0);
    }
    static const char *J7N[2] = {"Drucksensor 1 (J7, Abluft)", "Drucksensor 2 (J7, Zuluft)"};
    if (hw & HW_J7_PRESENT) {
        for (int i = 0; i < 2; i++) {
            int32_t v = i ? pr.j7_supply : pr.j7_exhaust;
            uint16_t mv = ha ? (i ? an.j7_2_mv : an.j7_1_mv) : 0;
            uint16_t z = i ? pr.j7_zero_2_mv : pr.j7_zero_1_mv;
            bool zv = pr.j7_zero_valid & (1u << i);
            if (!z) /* AVR firmware before protocol 8: fixed 1.0 V */
                z = 1000;
            mv_text(info_txt, sizeof info_txt,
                    zv ? "%u.%03u V, Nullpunkt %u.%03u V (im Stillstand gemessen)" : "%u.%03u V, Nullpunkt %u.%03u V (nominal)",
                    mv, z);
            if (!hp || v == PROTO_INVALID_I32)
                sens_add(&sb, J7N[i], hp ? "fault" : "wait", info_txt, "–");
            else
                sens_add(&sb, J7N[i], "ok", info_txt, "%.1f Pa", v / 1000.0);
        }
    }
    /* fans */
    static const char *FN[2] = {"Tacho Abluftventilator", "Tacho Zuluftventilator"};
    for (int i = 0; i < 2; i++) {
        unsigned rpm = i ? f.rpm_supply : f.rpm_exhaust, set = i ? f.rpm_set_supply : f.rpm_set_exhaust;
        unsigned out = ((i ? f.out_supply : f.out_exhaust) * 100u + 127u) / 255u;
        snprintf(info_txt, sizeof info_txt, "Sollwert %u U/min, Ausgang %u %%", set, out);
        if (!on || !hf)
            sens_add(&sb, FN[i], "wait", "", "–");
        else
            sens_add(&sb, FN[i], out >= 50 && rpm < 100 ? "fault" : "ok", info_txt, "%u U/min (%u.%u Hz)", rpm,
                     rpm / 60u, (rpm % 60u) / 6u);
    }
    /* clock */
    if (hw & HW_RTC)
        sens_add(&sb, "Uhr (RTC)", hs && (s.faults & FAULT_BIT(FAULT_RTC)) ? "fault" : "ok",
                 hs && (s.faults & FAULT_BIT(FAULT_RTC)) ? "Zeit verloren (Batterie?), vom Modul neu gestellt" : "DS3231",
                 "%s", "vorhanden");
    /* J8 inputs (0-10 V): pin 2 / 4 contact (level 1 / 3, as the original) or sensor, pin 7 external flow */
    if (on && ha) {
        int32_t md[2] = {J8_MODE_CONTACT, J8_MODE_CONTACT}, fs[2] = {2000, 100};
        get_cfg(CFG_J8_AQ_MODE, &md[0]);
        get_cfg(CFG_J8_RH_MODE, &md[1]);
        get_cfg(CFG_J8_AQ_FULL, &fs[0]);
        get_cfg(CFG_J8_RH_FULL, &fs[1]);
        const uint16_t mv[2] = {an.j8_aq_mv, an.j8_rh_mv};
        static const char *JN[2] = {"J8 Pin 2 (Luftqualität)", "J8 Pin 4 (Feuchte)"};
        for (int i = 0; i < 2; i++) {
            if (md[i] == J8_MODE_OFF)
                sens_add(&sb, JN[i], "info", "nicht benutzt", "%.1f V", mv[i] / 1000.0);
            else if (md[i] == J8_MODE_CONTACT)
                sens_add(&sb, JN[i], "info", i ? "Kontakt: Stufe 3, wenn geschlossen (+12 V)" : "Kontakt: Stufe 1, wenn geschlossen (+12 V)",
                         "%.1f V, %s", mv[i] / 1000.0, mv[i] > 6000 ? "geschlossen" : "offen");
            else if (mv[i] < 100)
                sens_add(&sb, JN[i], "fault", "Sensor 0-10 V: keine Spannung", "%.1f V", mv[i] / 1000.0);
            else
                sens_add(&sb, JN[i], "ok", "Sensor 0-10 V", i ? "%.1f V = %.0f %%rF" : "%.1f V = %.0f ppm CO₂",
                         mv[i] / 1000.0, (double)mv[i] * fs[i] / 10000.0);
        }
        sens_add(&sb, "J8 Pin 7 (externer Volumenstrom)", "info", "3 V Stufe 1, 6 V Stufe 2, 9 V Stufe 3, unter 1,5 V keine",
                 "%.1f V%s", an.j8_vol_mv / 1000.0, an.j8_vol_mv > 1500 ? ", aktiv" : "");
    }
    /* sensor ports */
    static const char *KN[NODE_KINDS] = {"SHT45", "SCD41", "SGP41", "SPS30"};
    for (int i = 0; i < NODE_PORTS; i++) {
        for (int k = 0; k < NODE_KINDS; k++) {
            if (!nd[i][k].ms)
                continue;
            char name[24];
            snprintf(name, sizeof name, "%s %s", PORT[i], KN[k]);
            bool fresh = (uint32_t)(now_ms() - nd[i][k].ms) < 60000;
            const char *stt = fresh ? "ok" : "fault";
            const char *inf = fresh ? "" : "seit 60 s kein Messwert";
            switch (k + 1) {
            case NODE_SHT45: {
                node_sht45 v;
                memcpy(&v, nd[i][k].d, sizeof v);
                sens_add(&sb, name, stt, inf, "%.1f °C, %.0f %%rF", v.t / 100.0, v.rh / 100.0);
                break;
            }
            case NODE_SCD41: {
                node_scd41 v;
                memcpy(&v, nd[i][k].d, sizeof v);
                sens_add(&sb, name, stt, inf, "%u ppm, %.1f °C, %.0f %%rF", v.co2, v.t / 100.0, v.rh / 100.0);
                break;
            }
            case NODE_SGP41: {
                node_sgp41 v;
                memcpy(&v, nd[i][k].d, sizeof v);
                sens_add(&sb, name, v.conditioning ? "wait" : stt, v.conditioning ? "Konditionierung" : inf,
                         "VOC-Index %u, NOx-Index %u (roh %u / %u)", v.voc_index, v.nox_index, v.sraw_voc, v.sraw_nox);
                break;
            }
            case NODE_SPS30: {
                node_sps30 v;
                memcpy(&v, nd[i][k].d, sizeof v);
                sens_add(&sb, name, stt, inf, "PM2.5 %.1f µg/m³", v.mc_pm25 / 10.0);
                break;
            }
            default:
                break;
            }
        }
    }
    if (hc)
        sens_add(&sb, "CO₂-Regelsensor", "ok", c.flags & CO2_FLAG_CORRECTED ? "Grundlinie korrigiert" : "", "%u ppm",
                 c.ppm);
    size_t n = sens_end(&sb);
    if (!n)
        return 0;
    /* fan test */
    bool manual = on && hs && s.state == STATE_MANUAL;
    uint32_t ago = closed ? (now_ms() - closed) / 1000u : 0;
    int w = snprintf(buf + n, max - n,
                     ",\"fan_test\":{\"available\":%s,\"active\":%s,\"out_exhaust\":%u,\"out_supply\":%u,"
                     "\"rpm_exhaust\":%u,\"rpm_supply\":%u,\"closed_s_ago\":%ld,\"closed_pa\":%.1f}",
                     on && hp && pr.source != PSRC_NONE ? "true" : "false", manual ? "true" : "false",
                     (f.out_exhaust * 100u + 127u) / 255u, (f.out_supply * 100u + 127u) / 255u, f.rpm_exhaust,
                     f.rpm_supply, closed ? (long)ago : -1L, closed_mpa / 1000.0);
    if (w < 0 || (size_t)w >= max - n)
        return 0;
    return n + (size_t)w;
}

static const char *avr_fan_test(bool enable, uint8_t ex, uint8_t sup)
{
    if (!online())
        return "no answer from the AVR";
    if (ex > 100 || sup > 100)
        return "outputs 0-100 %";
    cmd_fan_manual c = {enable, (uint8_t)((ex * 255u + 50u) / 100u), (uint8_t)((sup * 255u + 50u) / 100u)};
    if (enable) {
        xSemaphoreTake(state_lock, portMAX_DELAY);
        manual_closed_ms = 0;
        xSemaphoreGive(state_lock);
    }
    uint8_t r = request(CMD_FAN_MANUAL, &c, sizeof c, 0, NULL, 0, NULL);
    return r == RES_OK            ? NULL
           : r == RES_BUSY        ? "calibration running"
           : r == RES_NO_HARDWARE ? "no pressure sensor: the open housing cannot be checked"
                                  : "not accepted by the AVR";
}

static const char *avr_bypass_mode(uint8_t mode)
{
    if (!online())
        return "no answer from the AVR";
    cmd_set_bypass_mode c = {mode};
    uint8_t r = request(CMD_SET_BYPASS_MODE, &c, sizeof c, 0, NULL, 0, NULL);
    return r == RES_OK            ? NULL
           : r == RES_BAD_VALUE   ? "mode: auto, open, closed or open_forced"
           : r == RES_NOT_POSSIBLE ? "not possible: bypass disabled, or outdoor air below T min (use open_forced)"
                                   : "not accepted by the AVR";
}

static const char *avr_beep(uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
    if (!online())
        return "no answer from the AVR";
    cmd_buzzer c = {count, on_ms, off_ms};
    return request(CMD_BUZZER, &c, sizeof c, 0, NULL, 0, NULL) == RES_OK ? NULL
                                                                         : "count 1-20, on/off 0-5000 ms";
}

static int avr_node_kinds(uint8_t port)
{
    if (port >= NODE_PORTS)
        return -1;
    xSemaphoreTake(state_lock, portMAX_DELAY);
    int k = have_presence ? presence.kinds[port] : -1;
    xSemaphoreGive(state_lock);
    return k;
}

static bool avr_node_read(uint8_t port, uint8_t kind, void *out, size_t len)
{
    if (port >= NODE_PORTS || kind < 1 || kind > NODE_KINDS)
        return false;
    xSemaphoreTake(state_lock, portMAX_DELAY);
    const typeof(node[0][0]) *n = &node[port][kind - 1];
    bool ok = n->ms && (uint32_t)(now_ms() - n->ms) < 60000 && n->len >= len;
    if (ok)
        memcpy(out, n->d, len);
    xSemaphoreGive(state_lock);
    return ok;
}

static bool avr_sensor_map(int32_t *map, int32_t *view)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    bool ok = have_smap;
    *map = smap;
    *view = rview;
    xSemaphoreGive(state_lock);
    return ok;
}

static int avr_co2_port(void)
{
    xSemaphoreTake(state_lock, portMAX_DELAY);
    int p = co2_ms && (uint32_t)(now_ms() - co2_ms) < 30000 && co2.port < NODE_PORTS ? co2.port : -1;
    xSemaphoreGive(state_lock);
    return p;
}

static size_t avr_params_json(char *buf, size_t max)
{
    int32_t v[128];
    uint8_t total;
    if (!online() || !read_config(v, &total))
        return 0;
    size_t o = (size_t)snprintf(buf, max, "\"defaults\":%s,\"total\":%u,\"params\":[", started_with_defaults ? "true" : "false",
                                total);
    for (uint8_t id = 0; id < total && o < max; id++) {
        cmd_get_config c = {id};
        msg_config_meta m;
        uint8_t n = 0;
        if (request(CMD_GET_CONFIG_META, &c, sizeof c, MSG_CONFIG_META, &m, sizeof m, &n) == RES_OK && n >= sizeof m &&
            m.id == id)
            o += (size_t)snprintf(buf + o, max - o, "%s[%u,%ld,%ld,%ld,%ld,%ld,%ld]", id ? "," : "", id, (long)v[id],
                                  (long)m.def, (long)m.min, (long)m.max, (long)m.fmin, (long)m.fmax);
        else /* older AVR firmware without limits */
            o += (size_t)snprintf(buf + o, max - o, "%s[%u,%ld]", id ? "," : "", id, (long)v[id]);
    }
    if (o < max)
        o += (size_t)snprintf(buf + o, max - o, "]");
    /* values of the original board as reset target (user 11.12.2026): from its stored register image */
    uint8_t r48[P300_REGS], p120[P300_PROG_BYTES];
    bool pok;
    p300_import im;
    if (o < max && store_load_original(r48, p120, &pok)) {
        p300_import_regs(r48, &im);
        o += (size_t)snprintf(buf + o, max - o, ",\"original\":[");
        for (uint8_t i = 0; i < im.n_cfg && o < max; i++)
            o += (size_t)snprintf(buf + o, max - o, "%s[%u,%ld]", i ? "," : "", im.cfg[i].id, (long)im.cfg[i].value);
        if (o < max)
            o += (size_t)snprintf(buf + o, max - o, "]");
    }
    return o < max ? o : 0;
}

static const char *avr_param_set(uint8_t id, int32_t value, bool force)
{
    if (!online())
        return "no answer from the AVR";
    cmd_set_config c = {id, value};
    uint8_t r = request(force ? CMD_SET_CONFIG_FORCE : CMD_SET_CONFIG, &c, sizeof c, 0, NULL, 0, NULL);
    if (r == RES_OK) {
        ESP_LOGI(TAG, "installer page: config %u = %ld%s", id, (long)value, force ? " (force)" : "");
        smap_stale = true; /* cached values (sensor map, demand, flows) again */
        return NULL;
    }
    return r == RES_BAD_VALUE ? "outside the limits" : r == RES_BUSY ? "busy (calibration running)" : "not accepted by the AVR";
}

const device_ops AVR_OPS = {
    "avr", avr_start, avr_get_status, avr_set_level, avr_read_reg, avr_write_regs, avr_backup_json, avr_settings_crc,
    avr_busy, avr_cal_result, avr_weekly_calibration, avr_restore, avr_avr_fw_json, avr_faults, avr_setup_json,
    avr_setup_apply, avr_co2_cmd, avr_sensors_json, avr_fan_test, avr_bypass_mode, avr_beep, avr_node_kinds,
    avr_node_read, avr_co2_port, avr_sensor_map, avr_params_json, avr_param_set,
};

/* Gateway test (device.c, user 11.12.2026): before the gateway starts on the AVR link, tell the AVR to speak
 * Modbus there (CMD_GATEWAY_TEST). Its own UART driver for this, removed again. Up to 3 s for an AVR that is still
 * starting. Returns true with its ACK. */
bool avr_gateway_test_enter(void)
{
    const uart_config_t cfg = {
        .baud_rate = 1000000,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(UART_AVR, 512, 0, 0, NULL, 0) != ESP_OK)
        return false;
    uart_param_config(UART_AVR, &cfg);
    uart_set_pin(UART_AVR, CONFIG_P300_AVR_TX_GPIO, CONFIG_P300_AVR_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    bool ok = false;
    for (int t = 0; t < 10 && !ok; t++) {
        uint8_t f[8], b[64];
        uint16_t n = proto_build(f, CMD_GATEWAY_TEST, (uint8_t)(0xE0 + t), NULL, 0);
        uart_flush_input(UART_AVR);
        uart_write_bytes(UART_AVR, f, n);
        proto_parser p;
        memset(&p, 0, sizeof p);
        int64_t end = esp_timer_get_time() + 300000;
        while (!ok && esp_timer_get_time() < end) {
            int m = uart_read_bytes(UART_AVR, b, sizeof b, pdMS_TO_TICKS(20));
            for (int i = 0; i < m && !ok; i++)
                if (proto_parse_byte(&p, b[i], (uint32_t)(esp_timer_get_time() / 1000)) && p.type == MSG_ACK &&
                    p.len >= sizeof(msg_ack) && p.payload[1] == CMD_GATEWAY_TEST && p.payload[2] == RES_OK)
                    ok = true;
        }
    }
    uart_wait_tx_done(UART_AVR, pdMS_TO_TICKS(50));
    uart_driver_delete(UART_AVR);
    ESP_LOGI(TAG, "gateway test: AVR %s", ok ? "switched to Modbus" : "did not answer");
    return ok;
}
