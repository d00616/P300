/* Platform part of the XIAO link (AVR): sending and polling over the UART, framing in lib/proto.c. */
#include "proto.h"
#include "systick.h"
#include "uart.h"

static proto_parser parser;
static uint8_t tx_seq;
static uint32_t last_rx_ms;
static uint16_t dropped;

bool proto_send(uint8_t type, const void *payload, uint8_t len)
{
    if (uart_is_modbus())
        return false; /* gateway test: the link speaks Modbus */
    uint8_t frame[PROTO_MAX_PAYLOAD + 6];
    uint16_t n = proto_build(frame, type, tx_seq, payload, len);
    if (!uart_write(frame, n)) {
        dropped++;
        return false;
    }
    tx_seq++;
    return true;
}

void proto_ack(uint8_t ref_seq, uint8_t ref_type, uint8_t result)
{
    msg_ack a = {ref_seq, ref_type, result};
    proto_send(MSG_ACK, &a, sizeof a);
}

void proto_poll(void)
{
    int16_t c;
    uint8_t budget = 64; /* bounded work per main loop pass */
    if (uart_is_modbus())
        return;
    while (budget-- && (c = uart_read()) >= 0) {
        uint32_t now = millis();
        if (proto_parse_byte(&parser, (uint8_t)c, now)) {
            last_rx_ms = now;
            app_handle_command(parser.type, parser.seq, parser.payload, parser.len);
        }
    }
}

uint32_t proto_last_rx_ms(void) { return last_rx_ms; }
uint16_t proto_dropped(void) { return dropped; }
