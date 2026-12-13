#include "updi_port.h"

#include <string.h>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define UPDI_UART UART_NUM_0
#define UPDI_BAUD 115200 /* pymcuprog default (DEFAULT_SERIALUPDI_BAUD) */

static const char *TAG = "updi";
static bool open_;

static bool p_send(void *ctx, const uint8_t *b, size_t n)
{
    (void)ctx;
    if (uart_write_bytes(UPDI_UART, b, n) != (int)n)
        return false;
    uint8_t echo[64];
    for (size_t o = 0; o < n;) { /* single wire: every byte comes back */
        size_t k = n - o < sizeof echo ? n - o : sizeof echo;
        int r = uart_read_bytes(UPDI_UART, echo, k, pdMS_TO_TICKS(100));
        if (r != (int)k || memcmp(echo, b + o, k))
            return false;
        o += k;
    }
    return true;
}

static bool p_recv(void *ctx, uint8_t *b, size_t n, uint32_t timeout_ms)
{
    (void)ctx;
    return uart_read_bytes(UPDI_UART, b, n, pdMS_TO_TICKS(timeout_ms)) == (int)n;
}

static void p_break(void *ctx)
{
    (void)ctx;
    /* 0x00 at 300 baud 8E1: start bit + 8 zeros + parity 0 = 10 bit times = 33 ms low, twice (physical.py) */
    uart_set_baudrate(UPDI_UART, 300);
    uart_set_stop_bits(UPDI_UART, UART_STOP_BITS_1);
    const uint8_t z = 0;
    uint8_t echo;
    for (int i = 0; i < 2; i++) {
        uart_write_bytes(UPDI_UART, &z, 1);
        uart_read_bytes(UPDI_UART, &echo, 1, pdMS_TO_TICKS(200));
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    uart_set_baudrate(UPDI_UART, UPDI_BAUD);
    uart_set_stop_bits(UPDI_UART, UART_STOP_BITS_2);
    uart_flush_input(UPDI_UART);
}

bool updi_port_open(updi_port *port)
{
    const uart_config_t cfg = {
        .baud_rate = UPDI_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_EVEN,
        .stop_bits = UART_STOP_BITS_2,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    if (uart_driver_install(UPDI_UART, 1024, 0, 0, NULL, 0) != ESP_OK)
        return false;
    uart_param_config(UPDI_UART, &cfg);
    uart_set_pin(UPDI_UART, CONFIG_P300_UPDI_TX_GPIO, CONFIG_P300_UPDI_RX_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    /* without an AVR (gateway, wired by hand) D3 may be open: idle high, the missing echo then fails the probe at once */
    gpio_pullup_en(CONFIG_P300_UPDI_RX_GPIO);
    open_ = true;
    memset(port, 0, sizeof *port);
    port->send = p_send;
    port->recv = p_recv;
    port->double_break = p_break;
    /* like pymcuprog after opening the port: one 0x00 (a short break at the normal rate) */
    const uint8_t z = 0;
    uint8_t echo;
    uart_write_bytes(UPDI_UART, &z, 1);
    uart_read_bytes(UPDI_UART, &echo, 1, pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "UPDI on GPIO %d/%d", CONFIG_P300_UPDI_TX_GPIO, CONFIG_P300_UPDI_RX_GPIO);
    return true;
}

void updi_port_close(void)
{
    if (!open_)
        return;
    uart_driver_delete(UPDI_UART);
    /* release the pins: the AVR pulls UPDI up itself */
    gpio_reset_pin(CONFIG_P300_UPDI_TX_GPIO);
    gpio_reset_pin(CONFIG_P300_UPDI_RX_GPIO);
    open_ = false;
}
