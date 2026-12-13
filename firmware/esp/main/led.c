#include "led.h"

#include <string.h>

#include "device.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "settings.h"
#include "store.h"

/* device_avr.c */
int avr_led_state(void);

enum { P_OFF, P_ON, P_FAST, P_BLINK, P_FLASH, P_DOUBLE };
#define TICK_MS 50
#define DONE_ON_S 600 /* how long "migration done" stays on */

static volatile int override = -1;

void led_override(int on) { override = on; }

static void set(bool on)
{
#if CONFIG_P300_LED_GPIO >= 0
    gpio_set_level(CONFIG_P300_LED_GPIO, on ? 0 : 1);
#else
    (void)on;
#endif
}

static int pattern(void)
{
    if (!strcmp(device_mode(), "gateway")) {
        if (settings()->wizard_done)
            return P_OFF; /* permanent gateway: the LED stays dark */
        if (store_current())
            return P_ON; /* also after the unit was switched off: the data stays stored */
        device_status s;
        device_get_status(&s);
        return s.online ? P_BLINK : P_FLASH;
    }
    static int64_t done_us;
    switch (avr_led_state()) {
    case 1: done_us = 0; return P_FAST;
    case 2: return P_DOUBLE;
    case 3:
        if (!done_us)
            done_us = esp_timer_get_time();
        return esp_timer_get_time() - done_us < (int64_t)DONE_ON_S * 1000000 ? P_ON : P_OFF;
    default: return P_OFF;
    }
}

static bool level(int p, unsigned t) /* t: ticks within a period of 2 s */
{
    switch (p) {
    case P_ON: return true;
    case P_FAST: return (t / 2) & 1;  /* 100 ms on / 100 ms off */
    case P_BLINK: return (t / 5) & 1; /* 250 ms on / 250 ms off */
    case P_FLASH: return t < 2;
    case P_DOUBLE: return t < 2 || (t >= 5 && t < 7);
    default: return false;
    }
}

static void task(void *arg)
{
    unsigned t = 0;
    int p = P_OFF;
    for (;;) {
        if (t % 10 == 0) /* state twice per second */
            p = pattern();
        int o = override;
        set(o >= 0 ? o : level(p, t % 40));
        t++;
        vTaskDelay(pdMS_TO_TICKS(TICK_MS));
    }
}

void led_start(void)
{
#if CONFIG_P300_LED_GPIO >= 0
    gpio_reset_pin(CONFIG_P300_LED_GPIO);
    gpio_set_direction(CONFIG_P300_LED_GPIO, GPIO_MODE_OUTPUT);
    set(false);
    xTaskCreate(task, "led", 2560, NULL, 2, NULL);
#endif
}
