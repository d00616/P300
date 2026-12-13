#include "button.h"

#include "auth.h"
#include "led.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "net.h"
#include "sdkconfig.h"

static const char *TAG = "button";

static void task(void *arg)
{
    const int step = 50;
    int held = 0;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(step));
        bool pressed = gpio_get_level(CONFIG_P300_RESET_BUTTON_GPIO) == 0;
        if (pressed) {
            if (held < BUTTON_RESET_MS && (held += step) >= BUTTON_RESET_MS) {
                led_override(1);
                ESP_LOGW(TAG, "held 10 s: release to reset Wi-Fi and tokens");
            }
            continue;
        }
        if (held >= BUTTON_RESET_MS) {
            ESP_LOGW(TAG, "Wi-Fi and tokens reset (backups kept), restart into the setup");
            auth_reset();
            net_reset();
            for (int i = 0; i < 6; i++) { /* acknowledge: 3 blinks */
                led_override(i & 1);
                vTaskDelay(pdMS_TO_TICKS(150));
            }
            esp_restart();
        }
        held = 0;
    }
}

void button_start(void)
{
#if CONFIG_P300_RESET_BUTTON_GPIO >= 0
    gpio_reset_pin(CONFIG_P300_RESET_BUTTON_GPIO);
    gpio_set_direction(CONFIG_P300_RESET_BUTTON_GPIO, GPIO_MODE_INPUT);
    gpio_pullup_en(CONFIG_P300_RESET_BUTTON_GPIO);
    xTaskCreate(task, "button", 3072, NULL, 2, NULL);
#endif
}
