#ifndef CRC_H
#define CRC_H

#include <stddef.h>
#include <stdint.h>

/* CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final xor. Check value for "123456789": 0x29B1. */
uint16_t crc16_ccitt(uint16_t crc, const uint8_t *data, size_t len);

/* Sensirion CRC-8: poly 0x31, init 0xFF. Check value for {0xBE, 0xEF}: 0x92 (Sensirion datasheets). */
uint8_t crc8_sensirion(const uint8_t *data, size_t len);
/* Modbus RTU: polynomial 0xA001 (reflected), start 0xFFFF; sent low byte first */
uint16_t crc16_modbus(const uint8_t *data, size_t len);

#endif
