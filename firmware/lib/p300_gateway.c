#include "p300_gateway.h"

#include <string.h>

#include "crc.h"

enum gw_kind { GW_IDLE = 0, GW_REGS_A, GW_REGS_B, GW_PROG, GW_FWD, GW_WRITE, GW_SCAN, GW_EXTRA };

#define PROG_BYTES (P300_PROGRAMS * P300_PROG_SIZE)
#define PROG_CHUNKS ((PROG_BYTES + GW_PROG_CHUNK - 1) / GW_PROG_CHUNK)

static bool frame_crc_ok(const uint8_t *f, uint16_t len)
{
    if (len < 4)
        return false;
    uint16_t c = crc16_modbus(f, (size_t)(len - 2u));
    return f[len - 2] == (uint8_t)c && f[len - 1] == (uint8_t)(c >> 8);
}

static bool in_regs(uint16_t b) { return b < P300_REGS; }
static bool in_prog(uint16_t b) { return b >= P300_PROG_BASE && b < P300_PROG_BASE + PROG_BYTES; }

int16_t gw_read(const p300_gw *g, uint16_t a)
{
    if (in_regs(a))
        return g->regs_valid ? g->regs[a] : -1;
    if (in_prog(a))
        return g->prog_valid ? g->prog[a - P300_PROG_BASE] : -1;
    return -1;
}

/* byte range of a read request (direct: one byte per register, packed: two) */
static void byte_range(uint16_t addr, uint16_t count, uint16_t *first, uint16_t *n)
{
    if (addr >= P300_PACKED_BASE) {
        *first = (uint16_t)(2u * (addr - P300_PACKED_BASE));
        *n = (uint16_t)(2u * count);
    } else {
        *first = addr;
        *n = count;
    }
}

static bool covered(const p300_gw *g, uint16_t first, uint16_t n)
{
    if (!n)
        return false;
    for (uint16_t i = 0; i < n; i++)
        if (gw_read(g, (uint16_t)(first + i)) < 0)
            return false;
    return true;
}

void gw_init(p300_gw *g, uint32_t now)
{
    memset(g, 0, sizeof *g);
    g->next_poll_ms = now;
    g->next_prog_ms = now + 2000u; /* programs after the first register reads */
    g->next_extra_ms = now + 3000u;
    g->scan_block = GW_SCAN_IDLE;
}

int16_t gw_read_extra(const p300_gw *g, uint16_t a)
{
    if (!g->extra_valid || a < GW_EXTRA_FIRST || a >= GW_EXTRA_FIRST + sizeof g->extra)
        return -1;
    return g->extra[a - GW_EXTRA_FIRST];
}

/* own blocks of the capture: 2..GW_SCAN_BLOCKS-1 */
#define SCAN_OWN(m) ((uint16_t)((m) & ~3u))

static uint8_t scan_next(const p300_gw *g, uint8_t from)
{
    for (uint8_t i = from; i < GW_SCAN_BLOCKS; i++)
        if (SCAN_OWN(g->scan_mask) & (1u << i))
            return i;
    return GW_SCAN_IDLE;
}

void gw_scan(p300_gw *g, uint16_t mask, uint32_t interval_ms, uint32_t now)
{
    g->scan_mask = mask;
    g->scan_interval_ms = interval_ms < 1000u ? 1000u : interval_ms;
    g->next_scan_ms = now;
    g->scan_block = GW_SCAN_IDLE;
}

bool gw_online(const p300_gw *g, uint32_t now)
{
    return g->ever_answered && g->regs_valid && (uint32_t)(now - g->last_answer_ms) < GW_STALE_MS;
}

static int16_t ops_read(void *ctx, uint16_t a) { return gw_read((const p300_gw *)ctx, a); }

static uint8_t ops_write(void *ctx, uint16_t a, const uint8_t *v, uint8_t n)
{
    (void)ctx, (void)a, (void)v, (void)n;
    return MB_EX_FAILURE; /* writes are forwarded, never answered from the image */
}

uint16_t gw_fb_request(p300_gw *g, const uint8_t *req, uint16_t len, uint8_t *resp, uint16_t resp_max, uint32_t now)
{
    if (len < 8 || req[0] != P300_SLAVE_ADDR)
        return 0;
    if (!frame_crc_ok(req, len)) {
        g->bad_frames++;
        return 0;
    }
    if (!gw_online(g, now)) {
        g->fb_silent++;
        return 0;
    }
    if (req[1] == 0x03) {
        uint16_t first, n;
        byte_range((uint16_t)(req[2] << 8 | req[3]), (uint16_t)(req[4] << 8 | req[5]), &first, &n);
        if (covered(g, first, n)) {
            mb_slave_ops ops = {g, ops_read, ops_write};
            uint16_t r = mb_slave_handle(req, len, resp, resp_max, &ops);
            if (r)
                g->fb_answered++;
            return r;
        }
    }
    /* outside the image, or a write: to the mainboard (a newer request replaces one not yet sent) */
    memcpy(g->fwd, req, len);
    g->fwd_len = len;
    g->fwd_ms = now;
    return 0;
}

bool gw_write(p300_gw *g, uint16_t a, const uint8_t *vals, uint8_t n)
{
    if (!n || n > GW_WRITE_MAX)
        return false;
    for (uint8_t i = 0; i < n; i++) {
        uint16_t b = (uint16_t)(a + i);
        if (!(in_regs(b) || in_prog(b)) || b == P300_REG_VARIANT || b == P300_REG_SERVICE_TEST)
            return false; /* Reg 12 resets the original, Reg 47 starts its factory test */
    }
    uint8_t next = (uint8_t)((g->wq_head + 1u) % GW_WQ);
    if (next == g->wq_tail)
        return false;
    gw_write_req *w = &g->wq[g->wq_head];
    w->addr = a;
    w->n = n;
    memcpy(w->v, vals, n);
    g->wq_head = next;
    return true;
}

static uint16_t send(p300_gw *g, uint8_t kind, uint16_t addr, uint16_t count, uint16_t len, uint32_t now)
{
    g->pending = kind;
    g->pending_addr = addr;
    g->pending_count = count;
    g->sent_ms = now;
    return len;
}

uint16_t gw_mainboard_tx(p300_gw *g, uint8_t *out, uint32_t now)
{
    if (g->pending) {
        if ((uint32_t)(now - g->sent_ms) < GW_TIMEOUT_MS)
            return 0;
        g->timeouts++;
        if (g->pending == GW_WRITE)
            g->writes_failed++;
        if (g->pending == GW_SCAN) { /* drop the cycle: its blocks would not belong together */
            g->scan_block = GW_SCAN_IDLE;
            g->scan_lost++;
        }
        g->pending = GW_IDLE;
    }
    /* 1. request of the remote control */
    if (g->fwd_len) {
        uint16_t len = g->fwd_len;
        g->fwd_len = 0;
        if ((uint32_t)(now - g->fwd_ms) <= GW_FWD_MAX_AGE_MS) {
            memcpy(out, g->fwd, len);
            g->fb_forwarded++;
            return send(g, GW_FWD, (uint16_t)(out[2] << 8 | out[3]), 0, len, now);
        }
    }
    /* 2. own writes */
    if (g->wq_tail != g->wq_head) {
        gw_write_req *w = &g->wq[g->wq_tail];
        g->wq_tail = (uint8_t)((g->wq_tail + 1u) % GW_WQ);
        return send(g, GW_WRITE, w->addr, w->n, mb_build_write(out, w->addr, w->v, w->n), now);
    }
    /* 3. Reg 24-47 right after Reg 0-23 */
    if (g->regs_part & 0x80u) {
        g->regs_part &= (uint8_t)~0x80u;
        return send(g, GW_REGS_B, P300_PACKED_BASE + 12u, 12, mb_build_read(out, P300_PACKED_BASE + 12u, 12), now);
    }
    if ((int32_t)(now - g->next_poll_ms) >= 0) {
        g->next_poll_ms = now + GW_POLL_MS;
        g->polls++;
        return send(g, GW_REGS_A, P300_PACKED_BASE, 12, mb_build_read(out, P300_PACKED_BASE, 12), now);
    }
    /* 4. capture of the internal variables, block by block between the polls */
    if (g->scan_block == GW_SCAN_IDLE && g->scan_mask && (int32_t)(now - g->next_scan_ms) >= 0) {
        g->next_scan_ms = now + g->scan_interval_ms;
        g->scan_block = scan_next(g, 2);
        if (g->scan_block == GW_SCAN_IDLE && g->regs_valid) { /* only Reg 0-47 wanted */
            memcpy(g->scan_area, g->regs, P300_REGS);
            g->scan_seq++;
            g->scan_ms = now;
        }
    }
    if (g->scan_block != GW_SCAN_IDLE) {
        uint16_t addr = (uint16_t)(P300_PACKED_BASE + 12u * g->scan_block);
        return send(g, GW_SCAN, addr, 12, mb_build_read(out, addr, 12), now);
    }
    /* 5. block 2 for the sensor view (unless the capture reads it anyway) */
    if ((int32_t)(now - g->next_extra_ms) >= 0) {
        g->next_extra_ms = now + GW_EXTRA_POLL_MS;
        if (!(SCAN_OWN(g->scan_mask) & (1u << 2)) || g->scan_interval_ms > GW_EXTRA_POLL_MS) {
            uint16_t addr = (uint16_t)(P300_PACKED_BASE + GW_EXTRA_FIRST / 2u);
            return send(g, GW_EXTRA, addr, 12, mb_build_read(out, addr, 12), now);
        }
    }
    /* 6. timer programs, in chunks */
    if ((int32_t)(now - g->next_prog_ms) >= 0) {
        uint16_t addr = (uint16_t)(P300_PACKED_BASE + (P300_PROG_BASE + g->prog_chunk * GW_PROG_CHUNK) / 2u);
        return send(g, GW_PROG, addr, GW_PROG_CHUNK / 2u, mb_build_read(out, addr, GW_PROG_CHUNK / 2u), now);
    }
    return 0;
}

/* after a write: read the registers again at once, the programs too if one of them was written */
static void reread(p300_gw *g, uint16_t addr, uint32_t now)
{
    g->next_poll_ms = now;
    if (addr >= P300_PROG_BASE && addr < P300_PROG_BASE + PROG_BYTES) {
        g->prog_chunk = 0;
        g->next_prog_ms = now;
    }
}

uint16_t gw_mainboard_rx(p300_gw *g, const uint8_t *f, uint16_t len, uint8_t *fb_resp, uint16_t fb_max, uint32_t now)
{
    uint8_t kind = g->pending;
    if (!kind)
        return 0; /* nothing asked: noise or a late answer */
    if (!frame_crc_ok(f, len) || f[0] != P300_SLAVE_ADDR) {
        g->bad_frames++;
        return 0; /* keep waiting until the timeout */
    }
    g->pending = GW_IDLE;
    g->last_answer_ms = now;
    g->ever_answered = true;
    uint8_t data[GW_PROG_CHUNK > 24 ? GW_PROG_CHUNK : 24];
    switch (kind) {
    case GW_FWD: {
        uint16_t r = 0;
        if (len <= fb_max) {
            memcpy(fb_resp, f, len);
            r = len;
        }
        if (f[1] == 0x10) /* the remote control changed something: read it back */
            reread(g, g->pending_addr, now);
        return r;
    }
    case GW_WRITE:
        if (mb_parse_write(f, len, g->pending_addr, g->pending_count))
            g->writes_done++;
        else
            g->writes_failed++;
        reread(g, g->pending_addr, now);
        return 0;
    case GW_REGS_A:
    case GW_REGS_B:
        if (mb_parse_read(f, len, data, 24) == 24) {
            memcpy(g->regs + (kind == GW_REGS_A ? 0 : 24), data, 24);
            if (kind == GW_REGS_A) {
                g->regs_part |= 0x01u | 0x80u; /* bit 7: read Reg 24-47 next */
            } else {
                g->regs_part |= 0x02u;
                if ((g->regs_part & 0x03u) == 0x03u) {
                    g->regs_valid = true;
                    g->regs_ms = now;
                }
            }
        } else {
            g->bad_frames++;
        }
        return 0;
    case GW_SCAN:
        if (g->scan_block != GW_SCAN_IDLE && mb_parse_read(f, len, data, 24) == 24) {
            memcpy(g->scan_area + 24u * g->scan_block, data, 24);
            if (g->scan_block == 2) {
                memcpy(g->extra, data, 24);
                g->extra_valid = true;
                g->extra_ms = now;
            }
            g->scan_block = scan_next(g, (uint8_t)(g->scan_block + 1u));
            if (g->scan_block == GW_SCAN_IDLE) {
                if (g->regs_valid)
                    memcpy(g->scan_area, g->regs, P300_REGS);
                g->scan_seq++;
                g->scan_ms = now;
            }
        } else {
            g->bad_frames++;
            g->scan_block = GW_SCAN_IDLE;
            g->scan_lost++;
        }
        return 0;
    case GW_EXTRA:
        if (mb_parse_read(f, len, data, 24) == 24) {
            memcpy(g->extra, data, 24);
            g->extra_valid = true;
            g->extra_ms = now;
        } else {
            g->bad_frames++;
        }
        return 0;
    case GW_PROG:
        if (mb_parse_read(f, len, data, GW_PROG_CHUNK) == GW_PROG_CHUNK) {
            memcpy(g->prog + g->prog_chunk * GW_PROG_CHUNK, data, GW_PROG_CHUNK);
            g->prog_part |= (uint8_t)(1u << g->prog_chunk);
            if (++g->prog_chunk >= PROG_CHUNKS) {
                g->prog_chunk = 0;
                g->next_prog_ms = now + GW_PROG_POLL_MS;
                if (g->prog_part == (1u << PROG_CHUNKS) - 1u) {
                    g->prog_valid = true;
                    g->prog_ms = now;
                }
            }
        } else {
            g->bad_frames++;
        }
        return 0;
    default:
        return 0;
    }
}
