#ifndef PROTO_H
#define PROTO_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

/* Frame parser state; kept separate from the UART so it can be tested on the host. */
typedef struct {
    uint8_t state;
    uint8_t len, type, seq, pos;
    uint8_t payload[PROTO_MAX_PAYLOAD];
    uint8_t crc_lo;
    uint32_t last_byte_ms;
    uint16_t crc_errors;
} proto_parser;

/* Feeds one byte. Returns true when a complete, valid frame is in p->type/seq/len/payload. */
bool proto_parse_byte(proto_parser *p, uint8_t c, uint32_t now_ms);

/* Builds a frame into out (size >= len + 6). Returns the frame length. */
uint16_t proto_build(uint8_t *out, uint8_t type, uint8_t seq, const void *payload, uint8_t len);

/* Implemented by the platform (AVR: avr/src/proto_link.c) */
/* Sends a message with the running sequence number. Returns false if the UART buffer is full (message dropped). */
bool proto_send(uint8_t type, const void *payload, uint8_t len);
void proto_ack(uint8_t ref_seq, uint8_t ref_type, uint8_t result);
/* Reads the UART and calls app_handle_command() for each valid frame. */
void proto_poll(void);
uint32_t proto_last_rx_ms(void);
uint16_t proto_dropped(void);

/* Implemented by the application */
void app_handle_command(uint8_t type, uint8_t seq, const uint8_t *payload, uint8_t len);

#endif
