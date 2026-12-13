#include "crumb.h"

#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_private/panic_internal.h"
#include "riscv/rvruntime-frames.h"

static RTC_NOINIT_ATTR uint32_t mark_now, mark_check;
static uint32_t before;

/* Panic record (11.12.2026: gateway test crashed after 60 s, no serial console in the unit): the panic handler is
 * wrapped (CMakeLists.txt, -Wl,--wrap=esp_panic_handler) and keeps PC, RA, cause, trap value, SP and up to 8 words
 * from the stack that look like code addresses (a rough backtrace) in RTC memory. addr2line on the ELF of the same
 * build turns them into places. */
#define PANIC_MAGIC 0x50414E43u
#define PANIC_WORDS 8
typedef struct {
    uint32_t magic, pc, ra, cause, tval, sp, n, stack[PANIC_WORDS], check;
} panic_rec;
static RTC_NOINIT_ATTR panic_rec pan;
static panic_rec pan_before;

static uint32_t pan_sum(const panic_rec *p)
{
    uint32_t s = 0x13572468u;
    const uint32_t *w = (const uint32_t *)p;
    for (size_t i = 0; i < offsetof(panic_rec, check) / 4; i++)
        s = (s << 5 | s >> 27) ^ w[i];
    return s;
}

static bool code_addr(uint32_t a) { return (a >= 0x42000000u && a < 0x42800000u) || (a >= 0x40800000u && a < 0x40880000u); }

void __real_esp_panic_handler(panic_info_t *info);
void __wrap_esp_panic_handler(panic_info_t *info)
{
    const RvExcFrame *f = info ? (const RvExcFrame *)info->frame : NULL;
    memset(&pan, 0, sizeof pan);
    if (f) {
        pan.pc = f->mepc;
        pan.ra = f->ra;
        pan.cause = f->mcause;
        pan.tval = f->mtval;
        pan.sp = f->sp;
        const uint32_t *s = (const uint32_t *)f->sp;
        if (f->sp >= 0x40800000u && f->sp < 0x40880000u - 256u && !(f->sp & 3u))
            for (int i = 0; i < 64 && pan.n < PANIC_WORDS; i++)
                if (code_addr(s[i]))
                    pan.stack[pan.n++] = s[i];
    }
    pan.magic = PANIC_MAGIC;
    pan.check = pan_sum(&pan);
    __real_esp_panic_handler(info);
}

void crumb_init(void)
{
    before = mark_check == ~mark_now ? mark_now : 0; /* garbage after a power-up */
    crumb(0);
    if (pan.magic == PANIC_MAGIC && pan.check == pan_sum(&pan))
        pan_before = pan;
    memset(&pan, 0, sizeof pan);
}

void crumb(uint32_t m)
{
    mark_now = m;
    mark_check = ~m;
}

uint32_t crumb_before(void) { return before; }

size_t crumb_panic_json(char *b, size_t max)
{
    if (pan_before.magic != PANIC_MAGIC || max < 40)
        return 0;
    int o = snprintf(b, max, "\"panic\":{\"pc\":\"%08lX\",\"ra\":\"%08lX\",\"cause\":%lu,\"tval\":\"%08lX\",\"sp\":\"%08lX\",\"stack\":[",
                     (unsigned long)pan_before.pc, (unsigned long)pan_before.ra, (unsigned long)pan_before.cause,
                     (unsigned long)pan_before.tval, (unsigned long)pan_before.sp);
    for (uint32_t i = 0; i < pan_before.n && i < PANIC_WORDS && o > 0 && (size_t)o < max; i++)
        o += snprintf(b + o, max - o, "%s\"%08lX\"", i ? "," : "", (unsigned long)pan_before.stack[i]);
    if (o > 0 && (size_t)o + 3 < max)
        o += snprintf(b + o, max - o, "]}");
    return o > 0 && (size_t)o < max ? (size_t)o : 0;
}
