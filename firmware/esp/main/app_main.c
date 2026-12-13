/*
 * P300 XIAO firmware: network side of the P300-ESP32 mainboard, or gateway between remote control and an original
 * mainboard (menuconfig "P300"). The control of the unit stays with the AVR / the original; this firmware adds the
 * web UI, the API with tokens, MQTT for Home Assistant, versioned backups and updates.
 */
#include "crumb.h"
#include "air.h"
#include "auth.h"
#include "device.h"
#include "esp_log.h"
#include "maint.h"
#include "mqtt.h"
#include "notify.h"
#include "net.h"
#include "nvs_flash.h"
#include "selftest.h"
#include "settings.h"
#include "store.h"
#include "button.h"
#include "capture.h"
#include "co2log.h"
#include "update.h"
#include "led.h"
#include "driver/gpio.h"
#include "sdkconfig.h"
#include "web.h"
#include "zigbee.h"

static const char *TAG = "p300";

void app_main(void)
{
    /* Gateway TX towards the mainboard (D6): weak pull-up as early as possible, so COM pin 5 sees idle high while the
     * firmware starts (no external pull-up in the wiring; on the new mainboard D6 is the TX of the AVR link and goes
     * to an input of the AVR, the pull-up does not disturb it) */
    gpio_pullup_en(CONFIG_P300_MB_TX_GPIO);
    crumb_init();
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    settings_init();
    store_init();
    co2log_init();
    maint_init();
    notify_init();
    device_start(); /* early: the remote control / the AVR must get answers as soon as possible */
    air_start();
    led_start();
    auth_init();
    net_start();
    web_start();
    mqtt_start();
    if (!net_setup_mode())
        zigbee_start(); /* only with the setting on (and in a build with Zigbee) */
    store_task_start();
    capture_start_task();
    button_start();
    update_start();
    notify_start();
    /* a new image is confirmed only after the check of the unit (selftest.h), otherwise the previous one starts */
    selftest_start();
    ESP_LOGI(TAG, "running, mode %s, node %s", device_mode(), net_node_id());
}
