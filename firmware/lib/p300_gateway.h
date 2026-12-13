/*
 * Gateway between the remote control (radio module) and an original P300 mainboard, for the ESP without the new
 * board (test start, add-on variant). Portable, without hardware access: the platform feeds complete Modbus frames
 * from both UARTs and sends what this module returns.
 *
 *   remote control  --(UART A, ESP = slave)-->  gateway  --(UART B, ESP = master)-->  original mainboard
 *
 * - The ESP is the only master towards the mainboard: it polls Reg 0-47 every second, the radio address at the
 *   start and the 20 timer programs every minute. No collisions as with a pass-through proxy.
 * - Read requests of the remote control are answered at once from this image, as long as the mainboard answered
 *   within the last GW_STALE_MS (otherwise silence, like a dead mainboard: the remote control shows its error).
 * - Requests outside the image and all writes of the remote control are forwarded to the mainboard with priority
 *   and its answer is relayed; afterwards the image is read again.
 * - Own writes (web UI, MQTT) go through a small queue; Reg 12 and Reg 47 are refused.
 */
#ifndef P300_GATEWAY_H
#define P300_GATEWAY_H

#include <stdbool.h>
#include <stdint.h>

#include "modbus_rtu.h"
#include "p300_regs.h"

#define GW_POLL_MS 1000u          /* Reg 0-47, like the remote control when active */
#define GW_PROG_POLL_MS 60000u    /* timer programs */
#define GW_TIMEOUT_MS 300u        /* answer of the mainboard (original: about 40 ms) */
#define GW_STALE_MS 5000u         /* no answer for this long: the remote control gets no answer either */
#define GW_FWD_MAX_AGE_MS 500u    /* a forwarded request older than this is dropped (the remote control repeats) */
#define GW_WQ 4                   /* own write queue */
#define GW_WRITE_MAX 16           /* registers per own write */
/* Bytes per program read (4 programs = 12 registers). Never more than 12 registers per read, like the remote
 * control: a read of 60 registers overwrote RAM of the original behind its send buffer (observed 14.11.2026);
 * sizes between 13 and 59 registers are untested. */
#define GW_PROG_CHUNK 24
/* Capture of the internal variables of the original (replaces the SCAN of the Teensy, tools/teensy-mitschnitt in the
 * notes): block i = packed 0x0400 + 12 * i, 12 registers = 24 bytes, i < GW_SCAN_BLOCKS covers bytes 0x000-0x17F
 * (Reg 0-47, set values, pressures, integrators, state; docs/modbus-register.md). Blocks 0/1 are Reg 0-47 of the
 * poll and are not read again. Read only, never more than 12 registers per request. */
#define GW_SCAN_BLOCKS 16
#define GW_SCAN_BYTES (GW_SCAN_BLOCKS * 24)
#define GW_SCAN_IDLE 0xFF
/* Block 2 (bytes 0x30-0x47: pressure targets, fan outputs 0x3A/0x3B, differential pressures 0x3C/0x3D) is read every
 * GW_EXTRA_POLL_MS for the sensor view, 12 registers like every other read. */
#define GW_EXTRA_POLL_MS 5000u
#define GW_EXTRA_FIRST 0x30u

typedef struct {
    uint16_t addr;
    uint8_t n;
    uint8_t v[GW_WRITE_MAX];
} gw_write_req;

typedef struct {
    /* image of the original (byte addresses) */
    uint8_t regs[P300_REGS];
    uint8_t prog[P300_PROGRAMS * P300_PROG_SIZE];
    bool regs_valid, prog_valid;
    uint8_t regs_part;            /* bit 0: Reg 0-23 read, bit 1: Reg 24-47 read (valid when both) */
    uint8_t prog_part;            /* bit per chunk */
    uint32_t regs_ms, prog_ms;    /* last complete read */
    uint32_t last_answer_ms;      /* last valid answer of the mainboard */
    bool ever_answered;

    /* master side */
    uint8_t pending;              /* gw_kind of the request on the bus, 0 = bus free */
    uint16_t pending_addr, pending_count;
    uint32_t sent_ms;
    uint32_t next_poll_ms, next_prog_ms;
    uint8_t prog_chunk;

    /* request of the remote control waiting to be forwarded */
    uint8_t fwd[MB_MAX_FRAME];
    uint16_t fwd_len;
    uint32_t fwd_ms;

    /* capture (gw_scan) */
    uint16_t scan_mask;           /* bit i = block i (bits 0/1 come from the poll); 0 = off */
    uint32_t scan_interval_ms, next_scan_ms;
    uint8_t scan_block;           /* block on the bus or next in the running cycle, GW_SCAN_IDLE = none */
    uint8_t scan_area[GW_SCAN_BYTES]; /* last complete cycle (bytes 0-47 = Reg 0-47 at its end) */
    uint32_t scan_seq, scan_ms;   /* complete cycles, time of the last one */
    uint32_t scan_lost;           /* cycles dropped after a timeout */

    /* block 2 for the sensor view (gw_read_extra) */
    uint8_t extra[24];
    bool extra_valid;
    uint32_t extra_ms, next_extra_ms;

    gw_write_req wq[GW_WQ];
    uint8_t wq_head, wq_tail;

    /* statistics */
    uint32_t polls, timeouts, bad_frames, fb_answered, fb_forwarded, fb_silent, writes_done, writes_failed;
} p300_gw;

void gw_init(p300_gw *g, uint32_t now_ms);

/* Request frame from the remote control. Returns the length of an answer to send at once (in resp), or 0
 * (forwarded to the mainboard, not for us, or no valid image). */
uint16_t gw_fb_request(p300_gw *g, const uint8_t *req, uint16_t len, uint8_t *resp, uint16_t resp_max, uint32_t now);

/* Next frame for the mainboard, or 0 if the bus is busy or nothing is due. Call often (handles timeouts). */
uint16_t gw_mainboard_tx(p300_gw *g, uint8_t *out, uint32_t now);

/* Frame received from the mainboard. If it answers a forwarded request, the answer for the remote control is copied
 * to fb_resp and its length returned; otherwise 0. */
uint16_t gw_mainboard_rx(p300_gw *g, const uint8_t *frame, uint16_t len, uint8_t *fb_resp, uint16_t fb_max,
                         uint32_t now);

/* Own write (one byte value per register). false: refused (Reg 12/47, out of the image) or queue full. */
bool gw_write(p300_gw *g, uint16_t byte_addr, const uint8_t *vals, uint8_t n);

/* Capture: read the blocks in mask (bit i = packed 0x0400 + 12 * i) every interval_ms; mask 0 stops. A cycle
 * runs between the polls of Reg 0-47; scan_seq counts complete cycles, scan_area holds the last one. */
void gw_scan(p300_gw *g, uint16_t mask, uint32_t interval_ms, uint32_t now);

/* Byte from the image, -1 if not (yet) known */
int16_t gw_read(const p300_gw *g, uint16_t byte_addr);

/* Byte 0x30-0x47 of the original (block 2), -1 if not known; not used for answers to the remote control */
int16_t gw_read_extra(const p300_gw *g, uint16_t byte_addr);

/* true while the mainboard answers (image fresh enough to answer the remote control) */
bool gw_online(const p300_gw *g, uint32_t now);

#endif
