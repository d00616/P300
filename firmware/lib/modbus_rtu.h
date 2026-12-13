/*
 * Modbus RTU for the P300 bus (4800 8N1, slave address 1): frame reception by silence, master requests, slave
 * handler on the byte address model of the original mainboard (p300_regs.h). Portable C, no hardware access: the
 * platform feeds received bytes with a millisecond time stamp and sends the frames it gets back.
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdbool.h>
#include <stdint.h>

#define MB_MAX_FRAME 256
#define MB_GAP_MS 8               /* end of frame: > 3.5 characters at 4800 baud (7.3 ms) */

/* Exception codes */
enum { MB_EX_NONE = 0, MB_EX_FUNCTION = 1, MB_EX_ADDRESS = 2, MB_EX_VALUE = 3, MB_EX_FAILURE = 4 };

/* ---------------------------------------------------------------- frame reception */
typedef struct {
    uint8_t buf[MB_MAX_FRAME];
    uint16_t len;
    uint32_t last_ms;
    bool overflow;
} mb_rx;

/* Feeds one received byte. A byte after a gap >= MB_GAP_MS starts a new frame. */
void mb_rx_byte(mb_rx *rx, uint8_t b, uint32_t now_ms);
/* Returns the length of a complete frame once the line has been silent for MB_GAP_MS (and resets the receiver
 * for the next one), else 0. Overlong frames are dropped. The frame stays in rx->buf until the next byte. */
uint16_t mb_rx_frame(mb_rx *rx, uint32_t now_ms);

/* ---------------------------------------------------------------- master */
/* Read holding registers (0x03). Returns the frame length (8). */
uint8_t mb_build_read(uint8_t *buf, uint16_t addr, uint16_t count);
/* Write multiple registers (0x10), one byte value per register (high byte 0). buf >= 9 + 2n. Returns the length. */
uint16_t mb_build_write(uint8_t *buf, uint16_t addr, const uint8_t *vals, uint8_t n);
/* Checks a read response (slave 1, function 0x03, byte count, CRC) and copies the data bytes.
 * Returns the number of data bytes, or -1. */
int16_t mb_parse_read(const uint8_t *frame, uint16_t len, uint8_t *out, uint16_t out_max);
/* Checks a write response (echo of address and count). */
bool mb_parse_write(const uint8_t *frame, uint16_t len, uint16_t addr, uint16_t count);

/* ---------------------------------------------------------------- slave */
typedef struct {
    void *ctx;
    /* byte at a byte address of the original model, or -1 for an illegal address */
    int16_t (*read)(void *ctx, uint16_t byte_addr);
    /* n consecutive registers from byte_addr, one byte value each; returns an exception code (0 = accepted) */
    uint8_t (*write)(void *ctx, uint16_t byte_addr, const uint8_t *vals, uint8_t n);
} mb_slave_ops;

/* Handles a request frame. Returns the length of the response in resp, or 0 if nothing is to be sent (other
 * slave address, broadcast, CRC error, truncated frame). */
uint16_t mb_slave_handle(const uint8_t *req, uint16_t len, uint8_t *resp, uint16_t resp_max, const mb_slave_ops *ops);

#endif
