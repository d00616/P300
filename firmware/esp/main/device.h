/*
 * The ventilation unit as seen by the web UI, the API and (later) MQTT. Two implementations, chosen in menuconfig:
 *   device_gateway.c  ESP between remote control and original mainboard (test start, add-on variant)
 *   device_avr.c      ESP on the P300-ESP32 mainboard, link to the AVR (lib/protocol.h)
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "protocol.h"

#define DEV_T_UNKNOWN (-32768)

typedef struct {
    bool online;               /* the controller answers */
    uint8_t level;             /* user level 0-4 (p300_level.h), 0xFF unknown */
    int8_t program;            /* running timer program, -1 none / unknown */
    int16_t t_c10[4];          /* T1 outdoor, T2 supply, T3 extract, T4 exhaust in 0.1 degC: the measuring point, NTC
                                * or the SHT45 at its place as chosen (AVR setting sensor_map) */
    int16_t t_ntc_c10[4];      /* the NTC T1-T4 as measured */
    int16_t mcu_avr_c10;       /* AVR die temperature in 0.1 degC, DEV_T_UNKNOWN in gateway mode */
    uint16_t ram_avr_free;     /* AVR: bytes of RAM the stack never reached, 0 = unknown */
    uint32_t avr_uptime_s;     /* AVR: seconds since its start (MSG_INFO + time since), 0 = unknown */
    /* demand mode (AVR, 10.12.2026) */
    bool have_demand;          /* the values below are known (AVR mode, settings read) */
    bool demand_mode;          /* switch: demand instead of fixed flows */
    bool demand_on;            /* a profile runs now (level 1-3, not 1F); demand holds its state */
    msg_demand demand;
    uint16_t co2_target;       /* effective CO2 target (runtime or profile), 0 = off */
    uint16_t ext_co2;          /* runtime CO2 target set by the XIAO, 0xFFFF = profile */
    uint16_t ext_flow;         /* exact flow set by the XIAO (Home Assistant control), 0xFFFF = none */
    bool kindle;               /* kindling aid running (AVR, CMD_KINDLE): extract fan off */
    uint16_t flow_l1, flow_l3; /* exhaust flow of level 1 and level 3 (m3/h), 0 = unknown */
    uint8_t bypass_goal;       /* 0 cool, 1 warm */
    bool bypass_dew;           /* dew point check of the bypass */
    uint16_t flow_exhaust, flow_supply; /* m3/h */
    uint16_t rpm_exhaust, rpm_supply;
    uint8_t state;             /* Reg 26 of the original (p300_regs.h p300_state) */
    bool bypass_open;
    bool summer, sos;
    uint16_t base_flow;        /* m3/h at level 2 */
    uint8_t bypass_tmax, bypass_tmin; /* degC */
    uint32_t hours;
    uint16_t service_left_h;
    /* CO2 of the control sensor (AVR mode; baseline and demand are computed in the AVR) */
    bool co2_valid;
    uint16_t co2_ppm;          /* corrected value (used for the demand control) */
    uint16_t co2_raw;          /* as read from the sensor */
    int16_t co2_offset;        /* applied correction */
    uint16_t co2_baseline;     /* estimated outdoor level (raw), 0 = not yet */
    uint8_t co2_days;          /* days in the baseline */
    uint16_t co2_source_dlh;   /* estimated CO2 source of the home, 0.1 l/h; 0xFFFF = not yet */
    uint8_t co2_frc;           /* maintenance calibration: 0 idle, 1 waiting for a stable value, 2 running */
    /* automatic functions of the AVR (CTRL_F_* of protocol.h) */
    uint8_t ctrl_active;       /* acting now (night window, pre-ventilation, CO2 raise, bedroom estimate, baseline) */
    uint8_t ctrl_disabled;     /* switched off at runtime by the XIAO */
    uint8_t ctrl_funcs;        /* switched on in the settings (stored) */
    uint16_t auto_flow;        /* exhaust flow set by them (m3/h), 0 = flow of the level */
    /* error number as the remote control shows it (original Error 01-08, docs: bekannte-probleme), 0 = none */
    uint8_t error_code;
    uint8_t cal_state;         /* DEV_CAL_*: calibration none / running / ok / failed */
    uint8_t cal_step;          /* running calibration (AVR mode): step 1 bypass, 2 pre-run, 3 rest, 4 point, 5 regulate */
    uint8_t cal_point;         /* running calibration (AVR mode): 0 high point (50 Pa), 1 low point (35 Pa) */
} device_status;
enum { DEV_CAL_NONE = 0, DEV_CAL_RUNNING = 1, DEV_CAL_OK = 2, DEV_CAL_FAILED = 3 };

void device_start(void);
/* Gateway test (device.c): running now; _start marks it for the next boot (the caller restarts), NULL = ok, else
 * the reason. Ended by any restart. */
bool device_gateway_test(void);
const char *device_gateway_test_start(void);
bool device_get_status(device_status *s);
bool device_set_level(uint8_t user_level);
/* kindling aid (AVR mode): extract fan off, supply at least level 2 for the minutes of the setting; false = stop */
bool device_kindle(bool on);

/* Raw register model of the original (byte addresses, p300_regs.h). read: -1 unknown. write: false = refused. */
int16_t device_read_reg(uint16_t byte_addr);
bool device_write_regs(uint16_t byte_addr, const uint8_t *vals, uint8_t n);

/* Settings of the unit for the backup file as JSON members (without braces), e.g. "\"regs\":\"...\"".
 * Returns the length written (0 if nothing is known yet). */
size_t device_backup_json(char *buf, size_t max);

const char *device_mode(void);

/* AVR firmware (AVR mode): the AVR always runs exactly the image embedded in this XIAO firmware, also an older one
 * (downgrade after a rollback). JSON members: embedded / running CRC, match. 0 if not applicable. */
size_t device_avr_fw_json(char *buf, size_t max);

/* CRC over the settings of the unit (not measurements, hours, calibration); valid = false while unknown */
uint16_t device_settings_crc(bool *valid);
/* true while a calibration runs (no automatic update, no restore) */
bool device_busy(void);
/* result of the last calibration: 1 ok, 0 failed, -1 unknown / never calibrated */
int device_cal_result(void);
/* weekly calibration of the unit: weekday (0 = Sunday) and hour; false if none is scheduled */
bool device_weekly_calibration(int *wday, int *hour);
/* Restores the "original" / "avr" members of a backup document into the unit. NULL or an error text.
 * A calibration follows: regular with calibration data (from the backup or still valid in the AVR), else initial. */
#define RESTORE_SKIP_CAL 0x01 /* do not take over the calibration data of the backup */
#define RESTORE_NO_CAL_START 0x02 /* do not start a calibration afterwards (e.g. housing still open) */
struct cJSON;
const char *device_restore(const struct cJSON *root, unsigned flags);

/* CO2 maintenance calibration (forced recalibration in the AVR, sensor in outdoor / supply air): ref_ppm 0 = outdoor
 * level of the settings. Reset forgets the baseline history. false = not possible (gateway, no sensor, busy). */
bool device_co2_frc(uint16_t ref_ppm);
bool device_co2_frc_port(uint8_t port, uint16_t ref_ppm); /* SCD41 on port 0-4 (J30-J34), 0xFF = control sensor */
bool device_co2_abort(void);
bool device_co2_reset(void);
/* automatic functions of the AVR: switch CTRL_F_* off at runtime (until changed or link loss; stored switches: setup
 * keys co2_control, night_mode, ...); minimum exhaust flow e.g. from room sensors (0 = clear, minutes 0 = unlimited) */
bool device_ctrl_disable(uint8_t mask);
bool device_request_flow(uint16_t flow, uint16_t minutes);
/* Home Assistant control (AVR mode): exact exhaust flow, protection functions stay; 0xFFFF = back to the unit. Sent
 * again every 30 s; the AVR drops it after the link timeout. */
bool device_set_flow(uint16_t flow);
/* runtime CO2 target of the demand mode: 400-2000 ppm, 0 = CO2 control off, 0xFFFF = target of the profile */
bool device_demand_co2(uint16_t ppm);
bool device_ctrl_func(uint8_t bit, bool on); /* stored switch (CFG_CTRL_FUNCS), e.g. from Home Assistant */

/* Active faults (not warnings) as FAULT_BIT() mask of lib/protocol.h; gateway: derived from Reg 26 */
uint32_t device_faults(void);
size_t device_fault_text(uint32_t mask, char *buf, size_t max); /* "fan fault, ..." */

/* Setup assistant. JSON members describing what was found (without braces):
 *   AVR mode:  "avr_online", "defaults" (AVR started with factory settings), "restore" (what the automatic restore of
 *              a backup did), "hw" (pressure sensors, I2C multiplexer, clock), "ports" (sensors per port J30-J34),
 *              "unit" (basic settings of the unit), "cal" (1 calibrated, 0 failed, -1 not yet)
 *   gateway:   "original_online", "regs", "programs" (data of the original mainboard read)
 * Apply: {"rescan":true}, {"unit":{"variant":0,"base_flow":140,...}}, {"calibrate":true} (initial calibration),
 * {"calibrate_regular":true}. NULL or an error text. */
size_t device_setup_json(char *buf, size_t max);
const char *device_setup_apply(const struct cJSON *o);

/* Sensor nodes J30-J34 (AVR mode): sensor kinds found on a port as bits 1 << (kind - 1) of NODE_* (lib/protocol.h),
 * -1 = not known yet (no presence from the AVR) or gateway mode. Last reading of one sensor (node_sht45, ...): false
 * if there is none within 60 s. Port of the CO2 control sensor (its corrected value: device_status co2_ppm), -1 none. */
int device_node_kinds(uint8_t port);
bool device_node_read(uint8_t port, uint8_t kind, void *out, size_t len);
int device_co2_port(void);
/* AVR settings sensor_map / remote_view (CFG_SENSOR_MAP, CFG_REMOTE_VIEW in lib/protocol.h); false in gateway mode */
bool device_sensor_map(int32_t *map, int32_t *view);
/* installer page (AVR mode): "defaults":bool (the AVR started with the defaults, e.g. a blank board),"total":n,
 * "params":[[id,value,default,min,max,force_min,force_max],...] of all configuration values (lib/protocol.h CFG_*),
 * "original":[[id,value],...] the values taken from the original board, if its image is stored;
 * 0 = no AVR or buffer too small */
size_t device_params_json(char *buf, size_t max);
/* one configuration value; force: the wider limits (CMD_SET_CONFIG_FORCE). NULL = done, else the reason */
const char *device_param_set(uint8_t id, int32_t value, bool force);

/* Sensor view of the status page: JSON members without braces, "items":[{"name","state","value","info"},...]
 * (state: "ok", "fault", "wait", "info") and in AVR mode "fan_test":{...} (state of the fan test). */
size_t device_sensors_json(char *buf, size_t max);
/* Fan test with the housing open (AVR mode): outputs 0-100 % per fan; the AVR ends it after 10 min without a new
 * command, or at once when a pressure shows that the housing is closed. NULL or an error text. */
const char *device_fan_test(bool enable, uint8_t exhaust_pct, uint8_t supply_pct);
/* AVR mode: bypass mode (0 auto, 1 open, 2 closed, 3 open forced; held in RAM until changed or restart) and the
 * buzzer of the mainboard. NULL or an error text. */
const char *device_bypass_mode(uint8_t mode);
/* Heat recovery in % from T1-T4: supply side (T2 - T1) / (T3 - T1), extract side (T3 - T4) / (T3 - T1). Only while
 * the fans run and T3 - T1 >= HR_DT_MIN_C10; false otherwise. A balanced counter-flow exchanger gives both about
 * equal (original 05.12.2026: 78 / 83 %); both low: bypass open or exchanger turned (parallel flow, at most ~50 %);
 * far apart: air leaks between the streams. */
#define HR_DT_MIN_C10 80
static inline bool device_heat_recovery(const device_status *s, int *supply_pct, int *extract_pct)
{
    if (!s->online || s->level == 0 || s->level == 0xFF || s->rpm_exhaust < 500 || s->rpm_supply < 500)
        return false;
    for (int i = 0; i < 4; i++)
        if (s->t_c10[i] == DEV_T_UNKNOWN)
            return false;
    int dt = s->t_c10[2] - s->t_c10[0];
    if (dt < HR_DT_MIN_C10)
        return false;
    *supply_pct = ((s->t_c10[1] - s->t_c10[0]) * 100 + dt / 2) / dt;
    *extract_pct = ((s->t_c10[2] - s->t_c10[3]) * 100 + dt / 2) / dt;
    return true;
}
const char *device_beep(uint8_t count, uint16_t on_ms, uint16_t off_ms);

/* Shared: register image of the original (Reg 0-47) -> status (gateway, and AVR mode via CMD_P300_READ) */
void device_status_from_regs(const uint8_t *regs, device_status *s);

/* just before the restart into the update firmware (update.c): keep what must survive it (AVR mode: VOC baselines) */
void device_before_update(void);
