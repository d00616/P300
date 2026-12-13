/*
 * J9: Modbus RTU slave for the radio module of the original remote control (4800 8N1, slave address 1), with the
 * register model of the original mainboard (lib/p300_regs.h, lib/modbus_rtu.c). The same read/write functions
 * serve CMD_P300_READ / CMD_P300_WRITE of the XIAO.
 */
#ifndef J9_H
#define J9_H

#include <stdint.h>

void j9_init(void);           /* USART2 on PF0 (TX) / PF1 (RX) */
void j9_task(uint32_t now_ms); /* answers complete requests */

/* Register model of the original (byte addresses). read: -1 for an illegal address. write: Modbus exception code. */
int16_t j9_read(uint16_t byte_addr);
uint8_t j9_write(uint16_t byte_addr, const uint8_t *vals, uint8_t n);
/* Gateway test (CMD_GATEWAY_TEST): answers a Modbus request from the XIAO link with the same model; length of resp */
uint16_t j9_slave(const uint8_t *req, uint16_t n, uint8_t *resp, uint16_t max);
void j9_refresh(void);        /* take a fresh snapshot of the measured values before a series of j9_read() */

#endif
