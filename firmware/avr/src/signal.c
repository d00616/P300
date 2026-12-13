/*
 * Run LED, fault LED and buzzer.
 *
 * Run LED (D91) by state:
 *   startup             steady on
 *   normal              1 s on / 1 s off
 *   off (level 0)       0.1 s flash every 3 s
 *   calibration         4 Hz
 *   frost, supply cold  double flash every 2 s
 *   fan fault           off (fault LED shows the code)
 *   manual test         0.5 s on / 0.5 s off
 * Fault LED (D92): blink code of every active fault in turn: n flashes (0.2 s on / 0.3 s off), 1.5 s pause.
 * Buzzer (BZ1): a new fault (not warnings) beeps its code once; active faults repeat every buzzer_repeat_min.
 */
#include "signal.h"

#include <stdbool.h>

#include "board.h"
#include "protocol.h"
#include "settings.h"
#include "systick.h"

/* --- buzzer: queue of tone patterns --- */
typedef struct {
    uint8_t count;
    uint16_t on_ms, off_ms;
} beep_pattern;
#define BEEP_QUEUE 4
static beep_pattern queue[BEEP_QUEUE];
static uint8_t q_head, q_len;
static uint8_t beeps_left;
static bool tone_on;
static uint32_t beep_t;
static uint32_t repeat_t;

static void enqueue(uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
    if (q_len >= BEEP_QUEUE || !count)
        return;
    queue[(uint8_t)(q_head + q_len) % BEEP_QUEUE] = (beep_pattern){count, on_ms, off_ms};
    q_len++;
}

void signal_beep_code(uint8_t code)
{
    if (cfg(CFG_BUZZER_ENABLED))
        enqueue(code, 150, 250);
}

void signal_beep(uint8_t count, uint16_t on_ms, uint16_t off_ms) { enqueue(count, on_ms, off_ms); }

static void buzzer_task(uint32_t now)
{
    if (!beeps_left && !tone_on) {
        if (!q_len)
            return;
        if ((uint32_t)(now - beep_t) < 800u) /* gap between two patterns */
            return;
        beeps_left = queue[q_head].count;
        tone_on = false;
        beep_t = now - 1000u;
    }
    beep_pattern *p = &queue[q_head];
    if (tone_on) {
        if ((uint32_t)(now - beep_t) >= p->on_ms) {
            drv_set(DRV_BZ_bm, false);
            tone_on = false;
            beep_t = now;
            if (!--beeps_left) {
                q_head = (uint8_t)((q_head + 1u) % BEEP_QUEUE);
                q_len--;
            }
        }
    } else if (beeps_left && (uint32_t)(now - beep_t) >= p->off_ms) {
        drv_set(DRV_BZ_bm, true);
        tone_on = true;
        beep_t = now;
    }
}

/* --- run LED --- */
static bool run_pattern(uint32_t now, uint8_t state)
{
    uint16_t t;
    switch (state) {
    case STATE_STARTUP: return true;
    case STATE_NORMAL: return (now % 2000u) < 1000u;
    case STATE_OFF: return (now % 3000u) < 100u;
    case STATE_CALIBRATION: return (now % 250u) < 125u;
    case STATE_FROST:
    case STATE_FROST_STOP:
    case STATE_SUPPLY_COLD:
        t = (uint16_t)(now % 2000u);
        return t < 100u || (t >= 250u && t < 350u);
    case STATE_MANUAL: return (now % 1000u) < 500u;
    default: return false;
    }
}

/* --- fault LED --- */
static uint8_t blink_code; /* code currently shown */
static uint8_t blink_n;    /* flashes done */
static uint32_t blink_t;
static uint8_t blink_phase; /* 0 on, 1 off, 2 pause */

static uint8_t next_code(uint32_t faults, uint8_t after)
{
    for (uint8_t i = 1; i <= FAULT_COUNT; i++) {
        uint8_t c = (uint8_t)((after + i - 1u) % FAULT_COUNT + 1u);
        if (c < FAULT_COUNT && (faults & FAULT_BIT(c)))
            return c;
    }
    return 0;
}

static void fault_led_task(uint32_t now, uint32_t faults)
{
    if (!faults) {
        led_fault(false);
        blink_code = 0;
        return;
    }
    if (!blink_code || !(faults & FAULT_BIT(blink_code))) {
        blink_code = next_code(faults, blink_code);
        blink_n = 0;
        blink_phase = 0;
        blink_t = now;
        led_fault(true);
        return;
    }
    uint32_t dt = now - blink_t;
    switch (blink_phase) {
    case 0:
        if (dt >= 200u) {
            led_fault(false);
            blink_phase = 1;
            blink_t = now;
            blink_n++;
        }
        break;
    case 1:
        if (dt >= 300u) {
            if (blink_n >= blink_code) {
                blink_phase = 2;
            } else {
                led_fault(true);
                blink_phase = 0;
            }
            blink_t = now;
        }
        break;
    default:
        if (dt >= 1500u) {
            blink_code = next_code(faults, blink_code);
            blink_n = 0;
            blink_phase = 0;
            blink_t = now;
            led_fault(blink_code != 0);
        }
        break;
    }
}

void signal_init(void)
{
    /* lamp and buzzer test at power-up: both LEDs on, one short beep */
    led_run(true);
    led_fault(true);
    enqueue(1, 100, 0);
    repeat_t = millis();
}

void signal_task(uint32_t now, uint8_t state, uint32_t faults)
{
    if (now < 600u) /* lamp test */
        return;
    led_run(run_pattern(now, state));
    fault_led_task(now, faults);

    int32_t rep = cfg(CFG_BUZZER_REPEAT_MIN);
    uint32_t errors = faults & ~FAULT_WARNINGS;
    if (rep && errors && (uint32_t)(now - repeat_t) >= (uint32_t)rep * 60000u) {
        repeat_t = now;
        for (uint8_t c = 1; c < FAULT_COUNT; c++)
            if (errors & FAULT_BIT(c))
                signal_beep_code(c);
    } else if (!errors) {
        repeat_t = now;
    }
    buzzer_task(now);
}
