/*
 * Read-only tap of the AVR link (AVR mode) for diagnosis on a PC: POST /api/avr/tap opens a plain TCP port for
 * exactly the address that asked, with a one-time token. Every frame in both directions (commands XIAO -> AVR and
 * messages AVR -> XIAO) is copied to the connection, nothing from the client reaches the AVR.
 *
 * Session: the client connects within TAP_ACCEPT_S and sends the token followed by '\n' within TAP_TOKEN_S, then it
 * receives records until it disconnects. One session at a time; the token is used up with the connection (also a
 * wrong one), a new session needs a new POST.
 *
 * Record (all little endian):  0xD5 | dir | ms (uint32, uptime of the XIAO) | len (uint8) | data[len]
 *   dir 0  bytes received from the AVR (raw, frames may be split over records)
 *   dir 1  one complete frame sent to the AVR
 *   dir 2  records lost (buffer full): data = uint32 count
 *   dir 3  text: session info at the start ("P300 tap 1 proto <n>")
 * Decoder: tools/avr_tap.py.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#define TAP_PORT 2323
#define TAP_ACCEPT_S 60   /* the port closes again if nobody connects */
#define TAP_TOKEN_S 5
#define TAP_BUF_BYTES 4096 /* allocated with the first session, kept */

enum { TAP_RX = 0, TAP_TX = 1, TAP_LOST = 2, TAP_INFO = 3 };

/* called once at start; on_connect runs in the tap task when a session begins (e.g. ask the AVR for a full status) */
void tap_init(void (*on_connect)(void));
/* from the UART paths: cheap no-op without a session, never blocks */
void tap_feed(uint8_t dir, const uint8_t *data, size_t n);
/* client_ip: IPv4 in network byte order. token: >= 33 bytes. Returns NULL or an error text. */
const char *tap_open(uint32_t client_ip, char *token);
