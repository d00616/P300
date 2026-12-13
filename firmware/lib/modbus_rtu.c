#include "modbus_rtu.h"

#include <string.h>

#include "crc.h"
#include "p300_regs.h"

static void put_crc(uint8_t *buf, uint16_t len)
{
    uint16_t crc = crc16_modbus(buf, len);
    buf[len] = (uint8_t)crc; /* low byte first */
    buf[len + 1] = (uint8_t)(crc >> 8);
}

static bool crc_ok(const uint8_t *frame, uint16_t len)
{
    if (len < 4)
        return false;
    uint16_t crc = crc16_modbus(frame, (size_t)len - 2u);
    return frame[len - 2] == (uint8_t)crc && frame[len - 1] == (uint8_t)(crc >> 8);
}

/* ---------------------------------------------------------------- frame reception */

void mb_rx_byte(mb_rx *rx, uint8_t b, uint32_t now_ms)
{
    if (rx->len && (uint32_t)(now_ms - rx->last_ms) >= MB_GAP_MS) {
        rx->len = 0; /* the previous frame was not collected: start over */
        rx->overflow = false;
    }
    if (rx->len < MB_MAX_FRAME)
        rx->buf[rx->len++] = b;
    else
        rx->overflow = true;
    rx->last_ms = now_ms;
}

uint16_t mb_rx_frame(mb_rx *rx, uint32_t now_ms)
{
    /* signed: on the AVR the main loop takes now_ms before the interrupt stores a later byte; unsigned, that
     * difference wrapped and cut the frame in the middle (found with the gateway test, 11.12.2026) */
    if (!rx->len || (int32_t)(now_ms - rx->last_ms) < (int32_t)MB_GAP_MS)
        return 0;
    uint16_t n = rx->overflow ? 0 : rx->len;
    rx->len = 0;
    rx->overflow = false;
    return n;
}

/* ---------------------------------------------------------------- master */

uint8_t mb_build_read(uint8_t *buf, uint16_t addr, uint16_t count)
{
    buf[0] = P300_SLAVE_ADDR;
    buf[1] = 0x03;
    buf[2] = (uint8_t)(addr >> 8);
    buf[3] = (uint8_t)addr;
    buf[4] = (uint8_t)(count >> 8);
    buf[5] = (uint8_t)count;
    put_crc(buf, 6);
    return 8;
}

uint16_t mb_build_write(uint8_t *buf, uint16_t addr, const uint8_t *vals, uint8_t n)
{
    buf[0] = P300_SLAVE_ADDR;
    buf[1] = 0x10;
    buf[2] = (uint8_t)(addr >> 8);
    buf[3] = (uint8_t)addr;
    buf[4] = 0;
    buf[5] = n;
    buf[6] = (uint8_t)(2u * n);
    for (uint8_t i = 0; i < n; i++) {
        buf[7 + 2 * i] = 0;
        buf[8 + 2 * i] = vals[i];
    }
    uint16_t len = (uint16_t)(7u + 2u * n);
    put_crc(buf, len);
    return (uint16_t)(len + 2u);
}

int16_t mb_parse_read(const uint8_t *frame, uint16_t len, uint8_t *out, uint16_t out_max)
{
    if (len < 5 || frame[0] != P300_SLAVE_ADDR || frame[1] != 0x03)
        return -1;
    uint8_t n = frame[2];
    if ((uint16_t)n + 5u != len || n > out_max || !crc_ok(frame, len))
        return -1;
    memcpy(out, frame + 3, n);
    return n;
}

bool mb_parse_write(const uint8_t *frame, uint16_t len, uint16_t addr, uint16_t count)
{
    return len == 8 && frame[0] == P300_SLAVE_ADDR && frame[1] == 0x10 && frame[2] == (uint8_t)(addr >> 8) &&
           frame[3] == (uint8_t)addr && frame[4] == (uint8_t)(count >> 8) && frame[5] == (uint8_t)count &&
           crc_ok(frame, len);
}

/* ---------------------------------------------------------------- slave */

static uint16_t exception(uint8_t *resp, uint8_t fn, uint8_t code)
{
    resp[0] = P300_SLAVE_ADDR;
    resp[1] = (uint8_t)(fn | 0x80u);
    resp[2] = code;
    put_crc(resp, 3);
    return 5;
}

uint16_t mb_slave_handle(const uint8_t *req, uint16_t len, uint8_t *resp, uint16_t resp_max, const mb_slave_ops *ops)
{
    if (len < 4 || req[0] != P300_SLAVE_ADDR || !crc_ok(req, len))
        return 0; /* not for us, broadcast or damaged: the original stays silent */
    uint8_t fn = req[1];
    if (fn == 0x03) {
        if (len != 8)
            return 0;
        uint16_t addr = (uint16_t)(req[2] << 8 | req[3]), count = (uint16_t)(req[4] << 8 | req[5]);
        if (count == 0 || count > 125 || 5u + 2u * count > resp_max)
            return exception(resp, fn, MB_EX_VALUE);
        resp[0] = P300_SLAVE_ADDR;
        resp[1] = 0x03;
        resp[2] = (uint8_t)(2u * count);
        for (uint16_t k = 0; k < count; k++) {
            int16_t hi, lo;
            if (addr >= P300_PACKED_BASE) { /* packed: two byte registers per Modbus register */
                uint16_t b = (uint16_t)(2u * (addr - P300_PACKED_BASE + k));
                hi = ops->read(ops->ctx, b);
                lo = ops->read(ops->ctx, (uint16_t)(b + 1u));
            } else {                        /* direct: one byte register, high byte 0 */
                hi = 0;
                lo = ops->read(ops->ctx, (uint16_t)(addr + k));
            }
            if (hi < 0 || lo < 0)
                return exception(resp, fn, MB_EX_ADDRESS);
            resp[3 + 2 * k] = (uint8_t)hi;
            resp[4 + 2 * k] = (uint8_t)lo;
        }
        uint16_t n = (uint16_t)(3u + 2u * count);
        put_crc(resp, n);
        return (uint16_t)(n + 2u);
    }
    if (fn == 0x10) {
        if (len < 9)
            return 0;
        uint16_t addr = (uint16_t)(req[2] << 8 | req[3]), count = (uint16_t)(req[4] << 8 | req[5]);
        if (count == 0 || count > 123 || req[6] != 2u * count || len != 9u + 2u * count)
            return exception(resp, fn, MB_EX_VALUE);
        if (addr >= P300_PACKED_BASE)
            return exception(resp, fn, MB_EX_ADDRESS); /* the remote control writes direct registers only */
        uint8_t vals[123];
        for (uint16_t k = 0; k < count; k++)
            vals[k] = req[8 + 2 * k]; /* byte registers: low byte */
        uint8_t ex = ops->write(ops->ctx, addr, vals, (uint8_t)count);
        if (ex)
            return exception(resp, fn, ex);
        memcpy(resp, req, 6); /* echo address and count */
        put_crc(resp, 6);
        return 8;
    }
    return exception(resp, fn, MB_EX_FUNCTION);
}
