/*
 * P300-ESP32 mainboard, U7 (AVR128DA48) firmware: entry point, command dispatch and periodic reports.
 * Build: see firmware/avr/README.md. Protocol: firmware/avr/PROTOCOL.md.
 */
#include <avr/cpufunc.h>
#include <avr/interrupt.h>
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <string.h>

#include "crc.h"
#include "modbus_rtu.h"
#include "p300_regs.h"

#include "analog.h"
#include "board.h"
#include "co2.h"
#include "control.h"
#include "demand.h"
#include "fan.h"
#include "j9.h"
#include "proto.h"
#include "sensors.h"
#include "settings.h"
#include "signal.h"
#include "systick.h"
#include "uart.h"

#ifndef FW_MAJOR /* from firmware/VERSION (Makefile) */
#define FW_MAJOR 0
#define FW_MINOR 0
#define FW_PATCH 0
#endif
#ifndef FW_BUILD
#define FW_BUILD 0UL /* set by the Makefile from git */
#endif
#ifndef FW_DIRTY
#define FW_DIRTY 0
#endif

static uint8_t reset_flags;
static uint8_t state_flags; /* INFO_* */
static uint16_t flash_crc;

/* CRC over the program image in flash (computed once at boot): lets the XIAO verify a firmware update byte-exact
 * against the .hex it flashed, over the bytes of the .hex in ascending address order. Two regions: .text plus
 * initialised data from 0, and .rodata, which avr-gcc places in the flash section mapped to 0x8000 (FLMAP, here at
 * flash 0x18000). The linker symbols are absolute addresses above 64 KB, hence the inline asm. */
#define FAR_SYM(name, out)                                                                                          \
    __asm__("ldi %A0, lo8(" #name ")\n\tldi %B0, hi8(" #name ")\n\tldi %C0, hh8(" #name ")\n\tclr %D0" : "=d"(out))
static uint16_t crc_far(uint16_t crc, uint32_t from, uint32_t to)
{
    for (uint32_t a = from; a < to; a++) {
        uint8_t b = pgm_read_byte_far(a);
        crc = crc16_ccitt(crc, &b, 1);
    }
    return crc;
}
static uint16_t compute_flash_crc(void)
{
    uint32_t data_end, ro_start, ro_end;
    FAR_SYM(__data_load_end, data_end);
    FAR_SYM(__rodata_load_start, ro_start);
    FAR_SYM(__rodata_load_end, ro_end);
    return crc_far(crc_far(0xFFFF, 0, data_end), ro_start, ro_end);
}
static uint32_t report_ms, status_ms;
static volatile mb_rx gw_rx;  /* gateway test: Modbus requests of the XIAO (uart_modbus) */
static bool gw_test_pending;   /* CMD_GATEWAY_TEST acknowledged: switch once the ACK is out */
static msg_status last_status;

static void wdt_on(void) { _PROTECTED_WRITE(WDT.CTRLA, WDT_PERIOD_1KCLK_gc); } /* ~1 s */
static inline void wdt_kick(void) { __asm__ __volatile__("wdr"); }

static void send_info(void)
{
    msg_info m;
    m.proto_version = PROTO_VERSION;
    m.fw_major = FW_MAJOR;
    m.fw_minor = FW_MINOR;
    m.fw_patch = FW_PATCH;
    m.reset_flags = reset_flags;
    m.hw_flags = (uint8_t)(sensors_hw_flags() | (control_j7_present() ? HW_J7_PRESENT : 0));
    m.uptime_s = millis() / 1000u;
    m.uart_errors = uart_errors();
    m.fw_build = FW_BUILD;
    m.fw_dirty = FW_DIRTY;
    m.fw_crc = flash_crc;
    m.operating_h = hours_get();
    m.service_left_h = service_left_h();
    m.state_flags = state_flags;
    proto_send(MSG_INFO, &m, sizeof m);
}

static void send_status(void)
{
    control_fill_status(&last_status);
    proto_send(MSG_STATUS, &last_status, sizeof last_status);
    status_ms = millis();
}

static void send_measurements(void)
{
    msg_fans f;
    control_fill_fans(&f);
    proto_send(MSG_FANS, &f, sizeof f);
    msg_temps t;
    control_fill_temps(&t);
    proto_send(MSG_TEMPS, &t, sizeof t);
    msg_pressure p;
    control_fill_pressure(&p);
    proto_send(MSG_PRESSURE, &p, sizeof p);
    msg_analog a;
    control_fill_analog(&a);
    proto_send(MSG_ANALOG, &a, sizeof a);
    demand_report();
}

static void send_time(void)
{
    msg_time m = {rtc_now(), rtc_time_valid()};
    proto_send(MSG_TIME, &m, sizeof m);
}

#define NEED(n)                                                                                                     \
    do {                                                                                                            \
        if (len != (n)) {                                                                                           \
            proto_ack(seq, type, RES_BAD_LENGTH);                                                                   \
            return;                                                                                                 \
        }                                                                                                           \
    } while (0)

void app_handle_command(uint8_t type, uint8_t seq, const uint8_t *pl, uint8_t len)
{
    control_link_seen(millis());
    uint8_t res = RES_OK;
    switch (type) {
    case CMD_PING:
        break;
    case CMD_GET_INFO:
        proto_ack(seq, type, RES_OK);
        send_info();
        return;
    case CMD_GET_STATUS:
        proto_ack(seq, type, RES_OK);
        send_status();
        send_measurements();
        nodes_send_presence();
        return;
    case CMD_SET_LEVEL: {
        NEED(sizeof(cmd_set_level));
        cmd_set_level c;
        memcpy(&c, pl, sizeof c);
        res = control_request_level(c.level, c.duration_min);
        break;
    }
    case CMD_CLEAR_LEVEL:
        control_clear_request();
        break;
    case CMD_SET_BYPASS_MODE:
        NEED(sizeof(cmd_set_bypass_mode));
        res = control_set_bypass_mode(pl[0]);
        break;
    case CMD_SET_OUTPUT:
        NEED(sizeof(cmd_set_output));
        res = control_set_output(pl[0], pl[1] != 0);
        break;
    case CMD_SET_IO:
        NEED(sizeof(cmd_set_io));
        res = control_set_io(pl[0]);
        break;
    case CMD_BUZZER: {
        NEED(sizeof(cmd_buzzer));
        cmd_buzzer c;
        memcpy(&c, pl, sizeof c);
        if (c.count > 20 || c.on_ms > 5000 || c.off_ms > 5000)
            res = RES_BAD_VALUE;
        else
            signal_beep(c.count, c.on_ms, c.off_ms);
        break;
    }
    case CMD_FAN_MANUAL:
        NEED(sizeof(cmd_fan_manual));
        res = control_fan_manual(pl[0] != 0, pl[1], pl[2]);
        break;
    case CMD_START_CALIBRATION:
        NEED(sizeof(cmd_start_calibration));
        res = control_start_calibration(pl[0]);
        break;
    case CMD_ABORT_CALIBRATION:
        res = control_abort_calibration();
        break;
    case CMD_CLEAR_FAULTS:
        control_clear_faults();
        break;
    case CMD_FILTER_CHANGED:
        control_filter_changed();
        break;
    case CMD_GET_CONFIG: {
        NEED(sizeof(cmd_get_config));
        if (pl[0] >= CFG_COUNT) {
            res = RES_BAD_VALUE;
            break;
        }
        proto_ack(seq, type, RES_OK);
        msg_config m = {pl[0], demand_cfg(pl[0])};
        proto_send(MSG_CONFIG, &m, sizeof m);
        return;
    }
    case CMD_SET_CONFIG:
    case CMD_SET_CONFIG_FORCE: {
        NEED(sizeof(cmd_set_config));
        cmd_set_config c;
        memcpy(&c, pl, sizeof c);
        res = cfg_set_ex(c.id, c.value, type == CMD_SET_CONFIG_FORCE);
        if (res == RES_OK) {
            msg_event e = {EV_CONFIG_CHANGED, c.id};
            proto_send(MSG_EVENT, &e, sizeof e);
        }
        break;
    }
    case CMD_CONFIG_DEFAULTS:
        cfg_defaults();
        break;
    case CMD_GET_CONFIG_META: {
        NEED(sizeof(cmd_get_config));
        if (pl[0] >= CFG_COUNT) {
            res = RES_BAD_VALUE;
            break;
        }
        int32_t v[5];
        cfg_meta_get(pl[0], v);
        msg_config_meta m = {pl[0], v[0], v[1], v[2], v[3], v[4]};
        proto_ack(seq, type, RES_OK);
        proto_send(MSG_CONFIG_META, &m, sizeof m);
        return;
    }
    case CMD_GET_CONFIG_ALL: {
        NEED(sizeof(cmd_get_config_all));
        if (pl[0] >= CFG_COUNT) {
            res = RES_BAD_VALUE;
            break;
        }
        msg_config_all m;
        m.first = pl[0];
        m.total = CFG_COUNT;
        m.count = (uint8_t)(CFG_COUNT - m.first > CONFIG_ALL_MAX ? CONFIG_ALL_MAX : CFG_COUNT - m.first);
        m.settings_crc = settings_crc();
        for (uint8_t i = 0; i < m.count; i++)
            m.value[i] = demand_cfg((uint8_t)(m.first + i));
        proto_ack(seq, type, RES_OK);
        proto_send(MSG_CONFIG_ALL, &m, (uint8_t)(5u + 4u * m.count));
        return;
    }
    case CMD_GET_TIME:
        proto_ack(seq, type, rtc_present() ? RES_OK : RES_NO_HARDWARE);
        send_time();
        return;
    case CMD_SET_TIME: {
        NEED(sizeof(cmd_set_time));
        cmd_set_time c;
        memcpy(&c, pl, sizeof c);
        res = rtc_set(c.local_time);
        break;
    }
    case CMD_GET_SCHEDULE: {
        NEED(sizeof(cmd_schedule_index));
        if (pl[0] >= SCHEDULE_ENTRIES) {
            res = RES_BAD_VALUE;
            break;
        }
        program_entry e;
        e.index = pl[0];
        memcpy(&e.level, control_remote()->programs[pl[0]], P300_PROG_SIZE);
        proto_ack(seq, type, RES_OK);
        proto_send(MSG_SCHEDULE, &e, sizeof e);
        return;
    }
    case CMD_SET_SCHEDULE: {
        NEED(sizeof(program_entry));
        program_entry c;
        memcpy(&c, pl, sizeof c);
        bool lv_ok = c.level <= 3 || c.level == P300_LEVEL_1F;
        if (c.index >= SCHEDULE_ENTRIES || (c.days & 0x80) || (c.days && !lv_ok) || c.start_h > 23 ||
            c.start_m > 59 || c.end_h > 23 || c.end_m > 59) {
            res = RES_BAD_VALUE;
            break;
        }
        control_remote_programs((uint8_t)(c.index * P300_PROG_SIZE), &c.level, P300_PROG_SIZE);
        break;
    }
    case CMD_P300_READ: {
        NEED(sizeof(cmd_p300_read));
        cmd_p300_read c;
        memcpy(&c, pl, sizeof c);
        msg_p300_regs m;
        if (!c.n || c.n > sizeof m.vals) {
            res = RES_BAD_VALUE;
            break;
        }
        j9_refresh();
        m.addr = c.addr;
        m.n = c.n;
        for (uint8_t i = 0; i < c.n; i++) {
            int16_t v = j9_read((uint16_t)(c.addr + i));
            m.vals[i] = v < 0 ? 0 : (uint8_t)v;
        }
        proto_ack(seq, type, RES_OK);
        proto_send(MSG_P300_REGS, &m, (uint8_t)(3u + c.n));
        return;
    }
    case CMD_P300_WRITE: {
        if (len < 4 || len != 3u + pl[2]) {
            res = RES_BAD_LENGTH;
            break;
        }
        cmd_p300_write c;
        memcpy(&c, pl, len);
        j9_refresh();
        res = j9_write(c.addr, c.vals, c.n) == MB_EX_NONE ? RES_OK : RES_BAD_VALUE;
        break;
    }
    case CMD_SET_HOURS: {
        NEED(sizeof(cmd_set_hours));
        cmd_set_hours c;
        memcpy(&c, pl, sizeof c);
        if (c.hours > 0x00FFFFFFul || (c.service_left_h != 0xFFFF && c.service_left_h > SERVICE_INTERVAL_H)) {
            res = RES_BAD_VALUE;
            break;
        }
        hours_set(c.hours);
        if (c.service_left_h != 0xFFFF) {
            uint32_t used = SERVICE_INTERVAL_H - c.service_left_h;
            calibration()->service_start_h = c.hours > used ? c.hours - used : 0;
            calibration_save();
        }
        break;
    }
    case CMD_GET_CAL_DATA: {
        proto_ack(seq, type, RES_OK);
        calibration_data *d = calibration();
        msg_cal_data m = {d->status, d->point, d->rpm_exhaust, d->rpm_supply, d->ref_exhaust, d->ref_supply, d->count,
                          d->service_start_h};
        proto_send(MSG_CAL_DATA, &m, sizeof m);
        return;
    }
    case CMD_SET_CAL_DATA: {
        NEED(sizeof(msg_cal_data));
        msg_cal_data c;
        memcpy(&c, pl, sizeof c);
        if (c.status > CAL_FAILED || c.point > 1) {
            res = RES_BAD_VALUE;
            break;
        }
        if (control_state() == STATE_CALIBRATION) {
            res = RES_BUSY;
            break;
        }
        calibration_data *d = calibration();
        d->status = c.status;
        d->point = c.point;
        d->rpm_exhaust = c.rpm_exhaust;
        d->rpm_supply = c.rpm_supply;
        d->ref_exhaust = c.ref_exhaust;
        d->ref_supply = c.ref_supply;
        d->count = c.count;
        d->service_start_h = c.service_start_h;
        calibration_save();
        break;
    }
    case CMD_SPS30_CLEAN:
        NEED(sizeof(cmd_port));
        res = sps30_clean(pl[0]);
        break;
    case CMD_CO2_FRC: {
        NEED(sizeof(cmd_co2_frc));
        cmd_co2_frc c;
        memcpy(&c, pl, sizeof c);
        res = co2_cmd_frc(c.port, c.ref_ppm);
        break;
    }
    case CMD_CO2_ABORT:
        res = co2_cmd_abort();
        break;
    case CMD_CO2_RESET:
        res = co2_cmd_reset();
        break;
    case CMD_CTRL_DISABLE:
        NEED(sizeof(cmd_ctrl_disable));
        res = control_ctrl_disable(pl[0]);
        break;
    case CMD_KINDLE:
        NEED(1);
        res = control_kindle(pl[0] != 0);
        break;
    case CMD_SET_FLOW: {
        NEED(sizeof(cmd_request_flow));
        cmd_request_flow c;
        memcpy(&c, pl, sizeof c);
        res = control_set_flow(c.flow, c.duration_min);
        break;
    }
    case CMD_GAS_STATE: {
        NEED(sizeof(msg_gas_state));
        msg_gas_state c;
        memcpy(&c, pl, sizeof c);
        res = sgp41_restore(&c, millis());
        break;
    }
    case CMD_DEMAND_CO2: {
        NEED(sizeof(cmd_demand_co2));
        cmd_demand_co2 c;
        memcpy(&c, pl, sizeof c);
        res = demand_set_co2(c.ppm);
        break;
    }
    case CMD_REQUEST_FLOW: {
        NEED(sizeof(cmd_request_flow));
        cmd_request_flow c;
        memcpy(&c, pl, sizeof c);
        res = control_request_flow(c.flow, c.duration_min);
        break;
    }
    case CMD_RESCAN_NODES:
        proto_ack(seq, type, RES_OK);
        nodes_rescan();
        return;
    case CMD_GATEWAY_TEST:
        gw_test_pending = true;
        break;
    case CMD_REBOOT:
        NEED(sizeof(cmd_reboot));
        if (pl[0] != 0x5A) {
            res = RES_BAD_VALUE;
            break;
        }
        proto_ack(seq, type, RES_OK);
        while (uart_tx_free() < 1000u) /* let the ACK go out */
            ;
        _PROTECTED_WRITE(RSTCTRL.SWRR, RSTCTRL_SWRST_bm);
        return;
    default:
        res = RES_UNKNOWN_CMD;
        break;
    }
    proto_ack(seq, type, res);
}

/*
 * Factory reset with button SW1 held at power-up (works without the XIAO):
 *   held, stage 0 -> settings and timer programs to defaults, stage := 1 (3 beeps)
 *   held at the next power-up as well, stage 1 -> additionally clear the calibration, stage := 2 (5 beeps)
 *   not held -> stage := 0
 * Event EV_FACTORY_RESET reports the stage.
 */
static uint8_t factory_reset_at_boot(void)
{
    if (!frst_button()) {
        if (frst_stage())
            frst_set_stage(0);
        return 0;
    }
    uint8_t stage = frst_stage();
    cfg_defaults();
    schedule_defaults();
    if (stage >= 1) {
        calibration_clear();
        frst_set_stage(2);
        return 2;
    }
    frst_set_stage(1);
    return 1;
}

int main(void)
{
    reset_flags = RSTCTRL.RSTFR;
    RSTCTRL.RSTFR = reset_flags; /* clear */
    wdt_on();

    /* vectors at the start of the BOOT section: with BOOTSIZE set (settings in the flash, settings.c) they would
     * otherwise be expected behind it; without the fuse the whole flash is BOOT and nothing changes */
    _PROTECTED_WRITE(CPUINT.CTRLA, CPUINT_IVSEL_bm);
    board_init();
    uint8_t frst = 0;
    flash_crc = compute_flash_crc(); /* ~120 ms for 30 KB at 24 MHz, before the watchdog matters */
    settings_load();
    if (settings_defaults_loaded())
        state_flags |= INFO_DEFAULTS; /* new or erased AVR: the XIAO may restore its backup */
    if (!store_fuses_ok())
        state_flags |= INFO_STORE_FUSES; /* the XIAO sets the fuses */
    frst = factory_reset_at_boot(); /* defaults in RAM, written to the flash by settings_task */
    systick_init();
    uart_init();
    sei();
    analog_init();
    dac_init();
    fan_init();
    signal_init();
    {
        msg_event e = {EV_BOOT, reset_flags};
        proto_send(MSG_EVENT, &e, sizeof e);
    }
    if (frst) {
        signal_beep(frst == 1 ? 3 : 5, 150, 150);
        msg_event e = {EV_FACTORY_RESET, frst};
        proto_send(MSG_EVENT, &e, sizeof e);
    }
    co2_init();
    sensors_init();
    control_init();
    j9_init(); /* J9: Modbus slave for the radio module of the remote control */
    send_info();

    uint32_t btn_since = 0;
    bool btn_long = false;
    bool btn_armed = !btn_down(); /* still held from power-up (factory reset): wait for the release first */
    for (;;) {
        wdt_kick();
        uint32_t now = millis();
        hours_task(now);
        settings_task(now);
        /* SW1 at runtime, two stages: short press (50 ms - 3 s) = restart of the AVR; held >= 10 s (long beep as
         * confirmation while held) = EV_BUTTON_LONG, the XIAO resets Wi-Fi and login; 3-10 s = nothing */
        if (btn_down()) {
            if (!btn_since)
                btn_since = now ? now : 1;
            if (btn_armed && !btn_long && (uint32_t)(now - btn_since) >= 10000u) {
                btn_long = true;
                signal_beep(1, 1000, 0);
                msg_event e = {EV_BUTTON_LONG, 0};
                proto_send(MSG_EVENT, &e, sizeof e);
            }
        } else {
            if (btn_armed && btn_since && !btn_long && (uint32_t)(now - btn_since) >= 50u &&
                (uint32_t)(now - btn_since) < 3000u) {
                signal_beep(1, 300, 0);
                uint32_t t = millis();
                while ((uint32_t)(millis() - t) < 400u) {
                    wdt_kick();
                    signal_task(millis(), control_state(), control_faults());
                }
                _PROTECTED_WRITE(RSTCTRL.SWRR, RSTCTRL_SWRST_bm);
            }
            btn_since = 0;
            btn_long = false;
            btn_armed = true;
        }
        proto_poll();
        if (gw_test_pending) {
            gw_test_pending = false;
            uart_modbus(&gw_rx);
        }
        if (uart_is_modbus()) {
            static uint8_t req[MB_MAX_FRAME], resp[MB_MAX_FRAME];
            uint8_t sreg = SREG;
            cli();
            uint16_t n = mb_rx_frame((mb_rx *)&gw_rx, now);
            if (n)
                memcpy(req, (const void *)gw_rx.buf, n);
            SREG = sreg;
            if (n) {
                uint16_t len = j9_slave(req, n, resp, sizeof resp);
                if (len)
                    uart_write(resp, len);
            }
        }
        analog_task();
        sensors_task(now);
        co2_task(now);
        control_task(now);
        j9_task(now);
        signal_task(now, control_state(), control_faults());

        if ((uint32_t)(now - report_ms) >= (uint32_t)cfg(CFG_REPORT_PERIOD_MS)) {
            report_ms = now;
            send_measurements();
        }
        msg_status s;
        control_fill_status(&s);
        s.request_left_min = last_status.request_left_min; /* minute countdown alone is no reason to send */
        if (memcmp(&s, &last_status, sizeof s) || (uint32_t)(now - status_ms) >= 5000u)
            send_status();
    }
}
