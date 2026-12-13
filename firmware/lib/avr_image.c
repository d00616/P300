#include "avr_image.h"

#include <string.h>

#include "crc.h"

static uint32_t le32(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t le16(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

bool avr_image_parse(const uint8_t *b, size_t len, uint32_t flash_size, avr_image *img)
{
    memset(img, 0, sizeof *img);
    if (len < 20 || memcmp(b, "P3AVRIMG", 8) || le16(b + 8) != 1)
        return false;
    uint16_t n = le16(b + 10);
    uint32_t bytes = le32(b + 12);
    if (!n || n > AVR_IMAGE_MAX_SEGMENTS || len != 20u + 8u * n + bytes)
        return false;
    const uint8_t *data = b + 20 + 8 * n;
    uint32_t sum = 0, end = 0;
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < n; i++) {
        uint32_t a = le32(b + 20 + 8 * i), l = le32(b + 24 + 8 * i);
        if (!l || (i && a < end) || a > flash_size || l > flash_size - a || l > bytes - sum)
            return false;
        img->seg[i].addr = a;
        img->seg[i].len = l;
        img->seg[i].data = data + sum;
        crc = crc16_ccitt(crc, data + sum, l);
        sum += l;
        end = a + l;
    }
    if (sum != bytes || crc != le16(b + 16))
        return false;
    img->n = (uint8_t)n;
    img->bytes = bytes;
    img->crc = crc;
    return true;
}
