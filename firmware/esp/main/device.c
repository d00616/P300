/*
 * Mode detection at start: if an AVR answers on the UPDI pins (D2/D3), the XIAO sits on the P300-ESP32 mainboard
 * (AVR mode). Otherwise it runs alone as gateway between remote control and an original mainboard. The UARTs of the
 * chosen mode are configured only afterwards, so the pins brought out on J17 of the mainboard are never driven by
 * the gateway. A blank AVR also answers on UPDI and is then flashed (device_avr.c).
 */
#include "cJSON.h"
#include "device_ops.h"
#include "esp_log.h"
#include "protocol.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "updi_port.h"

static const char *TAG = "device";
static const device_ops *ops = &GATEWAY_OPS;
static bool gw_test;

/*
 * Gateway test (user 11.12.2026): the gateway mode runs on the new mainboard against the AVR, which answers on its
 * XIAO link like the original mainboard (CMD_GATEWAY_TEST). NVS "device"/"gwtest": 1 = start at the next boot,
 * 2 = running. Any restart of the XIAO ends it: with 2 it resets the AVR over UPDI (back to its own protocol) and
 * starts normally. So a power cut, the end button and a firmware update all lead back.
 */
static uint8_t gwtest_get(void)
{
    nvs_handle_t h;
    uint8_t v = 0;
    if (nvs_open("device", NVS_READONLY, &h) == ESP_OK) {
        nvs_get_u8(h, "gwtest", &v);
        nvs_close(h);
    }
    return v;
}

static void gwtest_set(uint8_t v)
{
    nvs_handle_t h;
    if (nvs_open("device", NVS_READWRITE, &h) != ESP_OK)
        return;
    nvs_set_u8(h, "gwtest", v);
    nvs_commit(h);
    nvs_close(h);
}

void device_start(void)
{
    updi_port p;
    bool avr = false;
    uint8_t t = gwtest_get();
    if (updi_port_open(&p)) {
        avr = updi_probe(&p) == UPDI_OK;
        if (avr && t == 2) {
            int r = updi_reset(&p);
            ESP_LOGI(TAG, "gateway test ends: AVR reset (%s)", updi_error(r));
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        updi_port_close();
    }
    if (t)
        gwtest_set(avr && t == 1 ? 2 : 0);
    if (avr && t == 1) {
        gw_test_ack = avr_gateway_test_enter();
        gw_test = true;
        ops = &GATEWAY_OPS;
        ESP_LOGI(TAG, "AVR found on UPDI: gateway test");
        gateway_test_start();
        return;
    }
    ops = avr ? &AVR_OPS : &GATEWAY_OPS;
    ESP_LOGI(TAG, "%s", avr ? "AVR found on UPDI: mainboard mode" : "no AVR on UPDI: gateway mode");
    ops->start();
}

bool device_gateway_test(void) { return gw_test; }

const char *device_gateway_test_start(void)
{
    if (ops != &AVR_OPS)
        return "only with the new mainboard";
    gwtest_set(1);
    return NULL;
}

const char *device_mode(void) { return ops->mode; }
bool device_get_status(device_status *s) { return ops->get_status(s); }
bool device_set_level(uint8_t l) { return ops->set_level(l); }
int16_t device_read_reg(uint16_t a) { return ops->read_reg(a); }
bool device_write_regs(uint16_t a, const uint8_t *v, uint8_t n) { return ops->write_regs(a, v, n); }
size_t device_backup_json(char *b, size_t m) { return ops->backup_json(b, m); }
uint16_t device_settings_crc(bool *valid) { return ops->settings_crc(valid); }
bool device_busy(void) { return ops->busy(); }
int device_cal_result(void) { return ops->cal_result(); }
bool device_weekly_calibration(int *wd, int *h) { return ops->weekly_calibration(wd, h); }
const char *device_restore(const struct cJSON *root, unsigned flags) { return ops->restore(root, flags); }
size_t device_avr_fw_json(char *b, size_t m) { return ops->avr_fw_json(b, m); }
uint32_t device_faults(void) { return ops->faults(); }
size_t device_setup_json(char *b, size_t m) { return ops->setup_json(b, m); }
const char *device_setup_apply(const struct cJSON *o) { return ops->setup_apply(o); }
bool device_co2_frc(uint16_t ref) { return ops->co2_cmd(CMD_CO2_FRC, ref, 0); }
bool device_co2_frc_port(uint8_t port, uint16_t ref)
{
    return ops->co2_cmd(CMD_CO2_FRC, ref, port < NODE_PORTS ? (uint16_t)(port + 1u) : 0); /* b: port + 1, 0 = control */
}
bool device_co2_abort(void) { return ops->co2_cmd(CMD_CO2_ABORT, 0, 0); }
bool device_co2_reset(void) { return ops->co2_cmd(CMD_CO2_RESET, 0, 0); }
bool device_ctrl_disable(uint8_t mask) { return ops->co2_cmd(CMD_CTRL_DISABLE, mask, 0); }
bool device_request_flow(uint16_t flow, uint16_t minutes) { return ops->co2_cmd(CMD_REQUEST_FLOW, flow, minutes); }
bool device_set_flow(uint16_t flow) { return ops->co2_cmd(CMD_SET_FLOW, flow, 0); }
bool device_kindle(bool on) { return ops->co2_cmd(CMD_KINDLE, on ? 1 : 0, 0); }
bool device_demand_co2(uint16_t ppm) { return ops->co2_cmd(CMD_DEMAND_CO2, ppm, 0); }
bool device_ctrl_func(uint8_t bit, bool on) { return ops->co2_cmd(CMD_SET_CONFIG, bit, on); }
size_t device_sensors_json(char *b, size_t m) { return ops->sensors_json(b, m); }
int device_node_kinds(uint8_t port) { return ops->node_kinds ? ops->node_kinds(port) : -1; }
bool device_node_read(uint8_t port, uint8_t kind, void *out, size_t len)
{
    return ops->node_read && ops->node_read(port, kind, out, len);
}
int device_co2_port(void) { return ops->co2_port ? ops->co2_port() : -1; }
bool device_sensor_map(int32_t *map, int32_t *view) { return ops->sensor_map && ops->sensor_map(map, view); }
size_t device_params_json(char *b, size_t m) { return ops->params_json ? ops->params_json(b, m) : 0; }
const char *device_param_set(uint8_t id, int32_t v, bool force)
{
    return ops->param_set ? ops->param_set(id, v, force) : "only with the new mainboard";
}
const char *device_fan_test(bool en, uint8_t ex, uint8_t sup) { return ops->fan_test(en, ex, sup); }
const char *device_bypass_mode(uint8_t mode) { return ops->bypass_mode(mode); }
const char *device_beep(uint8_t count, uint16_t on_ms, uint16_t off_ms) { return ops->beep(count, on_ms, off_ms); }

void device_before_update(void)
{
    if (ops == &AVR_OPS)
        avr_keep_for_update();
}
