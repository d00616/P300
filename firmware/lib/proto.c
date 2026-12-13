#include "proto.h"

#include <string.h>

#include "crc.h"

enum { ST_SYNC, ST_LEN, ST_TYPE, ST_SEQ, ST_PAYLOAD, ST_CRC_LO, ST_CRC_HI };

bool proto_parse_byte(proto_parser *p, uint8_t c, uint32_t now_ms)
{
    if (p->state != ST_SYNC && (uint32_t)(now_ms - p->last_byte_ms) > PROTO_INTERBYTE_TIMEOUT_MS)
        p->state = ST_SYNC; /* stale partial frame */
    p->last_byte_ms = now_ms;

    switch (p->state) {
    case ST_SYNC:
        if (c == PROTO_SYNC)
            p->state = ST_LEN;
        return false;
    case ST_LEN:
        if (c > PROTO_MAX_PAYLOAD) {
            p->state = (c == PROTO_SYNC) ? ST_LEN : ST_SYNC;
            return false;
        }
        p->len = c;
        p->state = ST_TYPE;
        return false;
    case ST_TYPE:
        p->type = c;
        p->state = ST_SEQ;
        return false;
    case ST_SEQ:
        p->seq = c;
        p->pos = 0;
        p->state = p->len ? ST_PAYLOAD : ST_CRC_LO;
        return false;
    case ST_PAYLOAD:
        p->payload[p->pos++] = c;
        if (p->pos >= p->len)
            p->state = ST_CRC_LO;
        return false;
    case ST_CRC_LO:
        p->crc_lo = c;
        p->state = ST_CRC_HI;
        return false;
    default: { /* ST_CRC_HI */
        p->state = ST_SYNC;
        uint8_t hdr[3] = {p->len, p->type, p->seq};
        uint16_t crc = crc16_ccitt(0xFFFF, hdr, 3);
        crc = crc16_ccitt(crc, p->payload, p->len);
        if (crc == (uint16_t)(p->crc_lo | ((uint16_t)c << 8)))
            return true;
        p->crc_errors++;
        return false;
    }
    }
}

uint16_t proto_build(uint8_t *out, uint8_t type, uint8_t seq, const void *payload, uint8_t len)
{
    out[0] = PROTO_SYNC;
    out[1] = len;
    out[2] = type;
    out[3] = seq;
    if (len)
        memcpy(&out[4], payload, len);
    uint16_t crc = crc16_ccitt(0xFFFF, &out[1], (size_t)len + 3u);
    out[4 + len] = (uint8_t)crc;
    out[5 + len] = (uint8_t)(crc >> 8);
    return (uint16_t)(len + 6u);
}
