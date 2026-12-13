/* USART0 on PA4 (TX) / PA5 (RX), interrupt driven ring buffers. */
#include "uart.h"

#include <avr/interrupt.h>
#include <avr/io.h>
#include <util/atomic.h>
#include <util/delay.h>

#include "systick.h"

#define RX_SIZE 256u /* power of two */
#define TX_SIZE 1024u

static volatile uint8_t rx_buf[RX_SIZE];
static volatile uint16_t rx_head, rx_tail;
static volatile uint8_t tx_buf[TX_SIZE];
static volatile uint16_t tx_head, tx_tail;
static volatile uint16_t err_count;
static volatile mb_rx *mb; /* != NULL: gateway test, bytes go to the Modbus receiver (uart_modbus) */

ISR(USART0_RXC_vect)
{
    uint8_t status = USART0.RXDATAH;
    uint8_t c = USART0.RXDATAL;
    if (status & (USART_BUFOVF_bm | USART_FERR_bm)) {
        err_count++;
        return;
    }
    if (mb) {
        mb_rx_byte((mb_rx *)mb, c, millis());
        return;
    }
    uint16_t next = (rx_head + 1u) & (RX_SIZE - 1u);
    if (next == rx_tail) {
        err_count++; /* software buffer full: drop */
        return;
    }
    rx_buf[rx_head] = c;
    rx_head = next;
}

ISR(USART0_DRE_vect)
{
    if (tx_tail == tx_head) {
        USART0.CTRLA &= (uint8_t)~USART_DREIE_bm;
        return;
    }
    USART0.TXDATAL = tx_buf[tx_tail];
    tx_tail = (tx_tail + 1u) & (TX_SIZE - 1u);
}

void uart_init(void)
{
    PORTMUX.USARTROUTEA = (PORTMUX.USARTROUTEA & (uint8_t)~PORTMUX_USART0_gm) | PORTMUX_USART0_ALT1_gc;
    PORTA.OUTSET = PIN4_bm; /* idle high */
    PORTA.DIRSET = PIN4_bm;
    PORTA.DIRCLR = PIN5_bm;
    PORTA.PIN5CTRL = PORT_PULLUPEN_bm; /* RX idles high even with the XIAO unplugged */
    USART0.BAUD = (uint16_t)((64UL * F_CPU) / (16UL * UART_BAUD));
    USART0.CTRLC = USART_CMODE_ASYNCHRONOUS_gc | USART_PMODE_DISABLED_gc | USART_SBMODE_1BIT_gc | USART_CHSIZE_8BIT_gc;
    USART0.CTRLA = USART_RXCIE_bm;
    USART0.CTRLB = USART_RXEN_bm | USART_TXEN_bm | USART_RXMODE_NORMAL_gc;
}

void uart_modbus(volatile mb_rx *rx)
{
    while (!uart_tx_empty())
        ;
    _delay_us(30); /* the last bytes (the ACK) leave TXDATA and the shift register: 10 us each at 1 Mbit/s */
    /* only the baud register: TX/RX stay enabled (switching CTRLB off and on left the line silent, 11.12.2026) */
    USART0.BAUD = (uint16_t)((64UL * F_CPU + 8UL * 4800UL) / (16UL * 4800UL));
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { mb = rx; rx_tail = rx_head; }
}

bool uart_is_modbus(void) { return mb != 0; }

uint16_t uart_tx_free(void)
{
    uint16_t used;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { used = (tx_head - tx_tail) & (TX_SIZE - 1u); }
    return (uint16_t)(TX_SIZE - 1u - used);
}

bool uart_write(const uint8_t *data, uint16_t len)
{
    if (uart_tx_free() < len)
        return false;
    for (uint16_t i = 0; i < len; i++) {
        uint16_t h = tx_head;
        tx_buf[h] = data[i];
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { tx_head = (h + 1u) & (TX_SIZE - 1u); }
    }
    USART0.CTRLA |= USART_DREIE_bm;
    return true;
}

int16_t uart_read(void)
{
    uint16_t head;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { head = rx_head; }
    if (rx_tail == head)
        return -1;
    uint8_t c = rx_buf[rx_tail];
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { rx_tail = (rx_tail + 1u) & (RX_SIZE - 1u); }
    return c;
}

uint16_t uart_errors(void)
{
    uint16_t v;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { v = err_count; }
    return v;
}

bool uart_tx_empty(void) { return uart_tx_free() == TX_SIZE - 1u; }
