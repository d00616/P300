#include "updi.h"

#include <string.h>

#include "protocol.h"

/* constants: pymcuprog serialupdi/constants.py */
#define SYNC 0x55
#define ACK 0x40
#define LDS 0x00
#define STS 0x40
#define LD 0x20
#define ST 0x60
#define LDCS 0x80
#define STCS 0xC0
#define REPEAT 0xA0
#define KEY 0xE0
#define PTR_INC 0x04
#define PTR_ADDRESS 0x08
#define ADDR24 0x08
#define DATA8 0x00
#define DATA16 0x01
#define DATA24 0x02
#define CS_STATUSA 0x00
#define CS_CTRLA 0x02
#define CS_CTRLB 0x03
#define ASI_KEY_STATUS 0x07
#define ASI_RESET_REQ 0x08
#define ASI_SYS_STATUS 0x0B
#define CTRLA_IBDLY (1u << 7)
#define CTRLA_RSD (1u << 3)
#define CTRLB_CCDETDIS (1u << 3)
#define CTRLB_UPDIDIS (1u << 2)
#define KEY_STATUS_NVMPROG (1u << 4)
#define SYS_NVMPROG (1u << 3)
#define SYS_LOCKSTATUS (1u << 0)
#define RESET_REQ_VALUE 0x59
/* NVM controller P:2 (nvmp2.py) */
#define NVM_CTRLA 0x00
#define NVM_STATUS 0x02
#define NVMCMD_NOCMD 0x00
#define NVMCMD_FLASH_WRITE 0x02
#define NVMCMD_FLASH_PAGE_ERASE 0x08
#define NVMCMD_EEPROM_ERASE_WRITE 0x13 /* also for the fuses */
#define FUSE_CODESIZE 7
#define FUSE_BOOTSIZE 8
#define NVM_STATUS_ERROR 0x30
#define NVM_STATUS_BUSY 0x03

#define TIMEOUT_MS 200
#define POLL_TRIES 200 /* NVM ready / unlock polls (each a few ms over the line) */

const updi_device UPDI_AVR128DA48 = {{0x1E, 0x97, 0x08}, 0x800000u, 0x20000u, 512, 0x1000, 0x1100, 0x1050};

/* ---------------------------------------------------------------- data link */
static bool tx(const updi_port *p, const uint8_t *b, size_t n) { return p->send(p->ctx, b, n); }
static bool rx(const updi_port *p, uint8_t *b, size_t n) { return p->recv(p->ctx, b, n, TIMEOUT_MS); }

static bool ack(const updi_port *p)
{
    uint8_t a;
    return rx(p, &a, 1) && a == ACK;
}

static bool stcs(const updi_port *p, uint8_t reg, uint8_t v)
{
    uint8_t b[3] = {SYNC, (uint8_t)(STCS | (reg & 0x0F)), v};
    return tx(p, b, 3);
}

static int ldcs(const updi_port *p, uint8_t reg)
{
    uint8_t b[2] = {SYNC, (uint8_t)(LDCS | (reg & 0x0F))}, v;
    return tx(p, b, 2) && rx(p, &v, 1) ? v : -1;
}

static void addr24(uint8_t *b, uint32_t a)
{
    b[0] = (uint8_t)a;
    b[1] = (uint8_t)(a >> 8);
    b[2] = (uint8_t)(a >> 16);
}

static int ld(const updi_port *p, uint32_t a)
{
    uint8_t b[5] = {SYNC, LDS | ADDR24 | DATA8}, v;
    addr24(b + 2, a);
    return tx(p, b, 5) && rx(p, &v, 1) ? v : -1;
}

static bool st(const updi_port *p, uint32_t a, uint8_t v)
{
    uint8_t b[5] = {SYNC, STS | ADDR24 | DATA8};
    addr24(b + 2, a);
    return tx(p, b, 5) && ack(p) && tx(p, &v, 1) && ack(p);
}

static bool st_ptr(const updi_port *p, uint32_t a)
{
    uint8_t b[5] = {SYNC, ST | PTR_ADDRESS | DATA24};
    addr24(b + 2, a);
    return tx(p, b, 5) && ack(p);
}

static bool repeat(const updi_port *p, uint16_t n) /* n = 1..256 */
{
    uint8_t b[3] = {SYNC, REPEAT, (uint8_t)(n - 1)};
    return tx(p, b, 3);
}

static bool read_block(const updi_port *p, uint32_t a, uint8_t *out, uint16_t n) /* n = 1..256 */
{
    uint8_t b[2] = {SYNC, LD | PTR_INC | DATA8};
    return st_ptr(p, a) && (n == 1 || repeat(p, n)) && tx(p, b, 2) && rx(p, out, n);
}

/* words to consecutive addresses, ACKs disabled during the block (link.py st_ptr_inc16) */
static bool write_words(const updi_port *p, uint32_t a, const uint8_t *data, uint16_t n_bytes) /* even, <= 512 */
{
    uint8_t b[2] = {SYNC, ST | PTR_INC | DATA16};
    return st_ptr(p, a) && repeat(p, (uint16_t)(n_bytes / 2)) && stcs(p, CS_CTRLA, CTRLA_IBDLY | CTRLA_RSD) &&
           tx(p, b, 2) && tx(p, data, n_bytes) && stcs(p, CS_CTRLA, CTRLA_IBDLY);
}

static bool link_init(const updi_port *p)
{
    for (int attempt = 0; attempt < 2; attempt++) {
        if (attempt)
            p->double_break(p->ctx);
        if (stcs(p, CS_CTRLB, CTRLB_CCDETDIS) && stcs(p, CS_CTRLA, CTRLA_IBDLY) && ldcs(p, CS_STATUSA) > 0)
            return true;
    }
    return false;
}

static bool reset(const updi_port *p, bool apply) { return stcs(p, ASI_RESET_REQ, apply ? RESET_REQ_VALUE : 0); }

static bool in_progmode(const updi_port *p)
{
    int s = ldcs(p, ASI_SYS_STATUS);
    return s >= 0 && (s & SYS_NVMPROG);
}

/* ---------------------------------------------------------------- application */
static int enter_progmode(const updi_port *p)
{
    if (in_progmode(p))
        return UPDI_OK;
    static const uint8_t key[] = "NVMProg ";
    uint8_t b[2 + 8] = {SYNC, KEY};
    for (int i = 0; i < 8; i++)
        b[2 + i] = key[7 - i]; /* sent in reverse order */
    if (!reset(p, true) || !tx(p, b, 2) || !tx(p, b + 2, 8))
        return UPDI_ERR_LINK;
    int ks = ldcs(p, ASI_KEY_STATUS);
    if (ks < 0 || !(ks & KEY_STATUS_NVMPROG))
        return UPDI_ERR_PROGMODE;
    if (!reset(p, true) || !reset(p, false))
        return UPDI_ERR_LINK;
    for (int i = 0; i < POLL_TRIES; i++) {
        int s = ldcs(p, ASI_SYS_STATUS);
        if (s < 0)
            return UPDI_ERR_LINK;
        if (!(s & SYS_LOCKSTATUS))
            return (s & SYS_NVMPROG) ? UPDI_OK : UPDI_ERR_PROGMODE;
    }
    return UPDI_ERR_LOCKED;
}

static void leave(const updi_port *p)
{
    reset(p, true);
    reset(p, false);
    stcs(p, CS_CTRLB, CTRLB_UPDIDIS | CTRLB_CCDETDIS);
}

static int nvm_ready(const updi_port *p, const updi_device *d)
{
    for (int i = 0; i < POLL_TRIES; i++) {
        int s = ld(p, (uint32_t)d->nvmctrl + NVM_STATUS);
        if (s < 0)
            return UPDI_ERR_LINK;
        if (s & NVM_STATUS_ERROR)
            return UPDI_ERR_NVM;
        if (!(s & NVM_STATUS_BUSY))
            return UPDI_OK;
    }
    return UPDI_ERR_NVM;
}

static int nvm_cmd(const updi_port *p, const updi_device *d, uint8_t cmd)
{
    return st(p, (uint32_t)d->nvmctrl + NVM_CTRLA, cmd) ? UPDI_OK : UPDI_ERR_LINK;
}

static int erase_page(const updi_port *p, const updi_device *d, uint32_t a)
{
    int r;
    if ((r = nvm_ready(p, d)) || (r = nvm_cmd(p, d, NVMCMD_FLASH_PAGE_ERASE)))
        return r;
    if (!st(p, a, 0xFF))
        return UPDI_ERR_LINK;
    int ready = nvm_ready(p, d);
    r = nvm_cmd(p, d, NVMCMD_NOCMD);
    return ready ? ready : r;
}

static int write_page(const updi_port *p, const updi_device *d, uint32_t a, const uint8_t *data, uint16_t n)
{
    int r;
    if ((r = nvm_ready(p, d)) || (r = nvm_cmd(p, d, NVMCMD_FLASH_WRITE)))
        return r;
    if (!write_words(p, a, data, n))
        return UPDI_ERR_LINK;
    int ready = nvm_ready(p, d);
    r = nvm_cmd(p, d, NVMCMD_NOCMD);
    return ready ? ready : r;
}

static int verify(const updi_port *p, uint32_t a, const uint8_t *data, uint16_t n)
{
    uint8_t buf[256];
    for (uint16_t o = 0; o < n; o = (uint16_t)(o + 256)) {
        uint16_t k = (uint16_t)(n - o < 256 ? n - o : 256);
        if (!read_block(p, a + o, buf, k))
            return UPDI_ERR_LINK;
        if (memcmp(buf, data + o, k))
            return UPDI_ERR_VERIFY;
    }
    return UPDI_OK;
}

static int write_fuse(const updi_port *p, const updi_device *d, uint8_t off, uint8_t v, bool *changed)
{
    uint32_t a = (uint32_t)d->fuses + off;
    int cur = ld(p, a);
    if (cur < 0)
        return UPDI_ERR_LINK;
    if (cur == v)
        return UPDI_OK;
    int r;
    if ((r = nvm_ready(p, d)) || (r = nvm_cmd(p, d, NVMCMD_EEPROM_ERASE_WRITE)))
        return r;
    if (!st(p, a, v))
        return UPDI_ERR_LINK;
    int ready = nvm_ready(p, d);
    r = nvm_cmd(p, d, NVMCMD_NOCMD);
    if (ready || r)
        return ready ? ready : r;
    *changed = true;
    cur = ld(p, a);
    return cur < 0 ? UPDI_ERR_LINK : cur == v ? UPDI_OK : UPDI_ERR_VERIFY;
}

static int write_fuses(const updi_port *p, const updi_device *d, bool *changed)
{
    int r = write_fuse(p, d, FUSE_CODESIZE, STORE_FUSE_CODESIZE, changed);
    return r ? r : write_fuse(p, d, FUSE_BOOTSIZE, STORE_FUSE_BOOTSIZE, changed);
}

static int start(const updi_port *p, const updi_device *d)
{
    if (!link_init(p))
        return UPDI_ERR_LINK;
    int r = enter_progmode(p);
    if (r)
        return r;
    uint8_t sig[3];
    if (!read_block(p, d->sigrow, sig, 3))
        return UPDI_ERR_LINK;
    return memcmp(sig, d->signature, 3) ? UPDI_ERR_SIGNATURE : UPDI_OK;
}

int updi_probe(const updi_port *p)
{
    if (!link_init(p))
        return UPDI_ERR_LINK;
    stcs(p, CS_CTRLB, CTRLB_UPDIDIS | CTRLB_CCDETDIS); /* UPDI off again; the application keeps running */
    return UPDI_OK;
}

int updi_reset(const updi_port *p)
{
    if (!link_init(p))
        return UPDI_ERR_LINK;
    leave(p);
    return UPDI_OK;
}

int updi_read_signature(const updi_port *p, const updi_device *d, uint8_t sig[3])
{
    if (!link_init(p))
        return UPDI_ERR_LINK;
    int r = enter_progmode(p);
    if (!r && !read_block(p, d->sigrow, sig, 3))
        r = UPDI_ERR_LINK;
    leave(p);
    return r;
}

int updi_flash(const updi_port *p, const updi_device *d, const avr_image *img)
{
    uint32_t total = 0, done = 0;
    for (uint8_t i = 0; i < img->n; i++) {
        if (img->seg[i].addr + img->seg[i].len > d->flash_size)
            return UPDI_ERR_IMAGE;
        total += img->seg[i].len;
    }
    int r = start(p, d);
    if (r) {
        leave(p);
        return r;
    }
    uint8_t page[512];
    if (d->page_size > sizeof page)
        return UPDI_ERR_IMAGE;
    for (uint8_t i = 0; i < img->n && !r; i++) {
        const avr_segment *s = &img->seg[i];
        uint32_t a = s->addr & ~(uint32_t)(d->page_size - 1);
        for (; a < s->addr + s->len && !r; a += d->page_size) {
            /* page content: image bytes where the segment covers it, 0xFF elsewhere (erased state) */
            memset(page, 0xFF, d->page_size);
            for (uint8_t k = 0; k < img->n; k++) { /* another segment may share the page */
                const avr_segment *t = &img->seg[k];
                uint32_t lo = t->addr > a ? t->addr : a;
                uint32_t hi = t->addr + t->len < a + d->page_size ? t->addr + t->len : a + d->page_size;
                if (lo < hi)
                    memcpy(page + (lo - a), t->data + (lo - t->addr), hi - lo);
            }
            uint32_t fa = d->flash_base + a;
            if (!(r = erase_page(p, d, fa)) && !(r = write_page(p, d, fa, page, d->page_size)))
                r = verify(p, fa, page, d->page_size);
            done += d->page_size;
            if (p->progress)
                p->progress(p->ctx, (uint8_t)(done * 100u / (total + d->page_size)));
        }
    }
    bool changed = false;
    if (!r)
        r = write_fuses(p, d, &changed);
    leave(p);
    if (!r && p->progress)
        p->progress(p->ctx, 100);
    return r;
}

int updi_set_fuses(const updi_port *p, const updi_device *d, bool *changed)
{
    *changed = false;
    int r = start(p, d);
    if (!r)
        r = write_fuses(p, d, changed);
    leave(p);
    return r;
}

const char *updi_error(int r)
{
    switch (r) {
    case UPDI_OK: return "ok";
    case UPDI_ERR_LINK: return "no UPDI answer";
    case UPDI_ERR_SIGNATURE: return "wrong device signature";
    case UPDI_ERR_LOCKED: return "device locked";
    case UPDI_ERR_PROGMODE: return "NVM programming not entered";
    case UPDI_ERR_NVM: return "NVM controller error";
    case UPDI_ERR_VERIFY: return "verify failed";
    case UPDI_ERR_IMAGE: return "image does not fit";
    default: return "unknown";
    }
}
