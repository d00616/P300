/*
 * AVR firmware image embedded in the XIAO firmware (built by firmware/tools/avrimg.py from the .hex of the same
 * release). Little endian:
 *   "P3AVRIMG" | u16 format (1) | u16 segments | u32 data bytes | u16 crc | u16 0 | segments x {u32 addr, u32 len} | data
 * crc = CRC-16/CCITT-FALSE over all data in segment order = msg_info.fw_crc of an AVR running this image.
 * Addresses are flash byte addresses (0 = start of the AVR flash).
 */
#ifndef AVR_IMAGE_H
#define AVR_IMAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define AVR_IMAGE_MAX_SEGMENTS 8

typedef struct {
    uint32_t addr, len;
    const uint8_t *data;
} avr_segment;

typedef struct {
    uint16_t crc;
    uint32_t bytes;
    uint8_t n;
    avr_segment seg[AVR_IMAGE_MAX_SEGMENTS];
} avr_image;

/* Checks magic, sizes, ascending non-overlapping segments within flash_size and the CRC. */
bool avr_image_parse(const uint8_t *buf, size_t len, uint32_t flash_size, avr_image *img);

#endif
