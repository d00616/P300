#ifndef UART_H
#define UART_H

#include <stdbool.h>
#include <stdint.h>

#include "modbus_rtu.h"

#define UART_BAUD 1000000UL /* 1 Mbit/s, 8N1; 24 MHz / 16 / 1 M -> BAUD register 96, exact */

void uart_init(void);
/* Queue bytes for sending. Returns false (and queues nothing) if the buffer lacks room. */
bool uart_write(const uint8_t *data, uint16_t len);
uint16_t uart_tx_free(void);
bool uart_tx_empty(void); /* nothing queued (the last byte may still be in the shift register) */
/* Next received byte, or -1 if none */
int16_t uart_read(void);
/* Gateway test (CMD_GATEWAY_TEST): waits until everything is sent, then 4800 baud, received bytes go to rx (from
 * the interrupt, with time stamp); until the next reset. */
void uart_modbus(volatile mb_rx *rx);
bool uart_is_modbus(void);
/* Count of receive overruns/frame errors since start (diagnostics) */
uint16_t uart_errors(void);

#endif
