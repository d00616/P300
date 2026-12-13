#ifndef SETTINGS_H
#define SETTINGS_H

#include <stdbool.h>
#include <stdint.h>

#include "protocol.h"

typedef struct {
    uint8_t status;         /* cal_status */
    uint8_t point;          /* 0 = high point, 1 = low point */
    uint16_t rpm_exhaust;   /* speeds that produced the target pressure */
    uint16_t rpm_supply;
    uint16_t ref_exhaust;   /* filter reference (initial calibration or after CMD_FILTER_CHANGED) */
    uint16_t ref_supply;
    uint16_t count;         /* successful calibrations */
    uint32_t service_start_h; /* operating hours when the service countdown was restarted (see service_left_h) */
} calibration_data;

void settings_load(void);         /* sets FAULT_CONFIG through the return value of settings_defaults_loaded() */
void settings_task(uint32_t now_ms); /* writes changed settings / programs to the flash (delayed, EV_STORE_*) */
bool store_fuses_ok(void);        /* fuses allow the firmware to write its settings pages (INFO_STORE_FUSES) */
bool settings_defaults_loaded(void);
int32_t cfg(uint8_t id);
int32_t cfg_original(uint8_t id); /* value clamped to the limits of the original (not the forced wider ones) */
uint8_t cfg_set(uint8_t id, int32_t value); /* proto_result; stored to the flash later; limits of the original */
uint8_t cfg_set_ex(uint8_t id, int32_t value, bool force); /* force: wider technical limits where defined */
bool cfg_outside_original(void);  /* a value was forced outside the limits of the original */
void cfg_defaults(void);
void cfg_meta_get(uint8_t id, int32_t out[5]); /* default, min, max, force min, force max */

calibration_data *calibration(void);
void calibration_save(void);

uint16_t settings_crc(void);      /* over config values and programs, see msg_status.settings_crc */
uint8_t *programs(void);          /* 20 x 6 bytes in the order of the original (level, days, start, end) */
void schedule_save(void);
void schedule_defaults(void);
void calibration_clear(void);

/* Operating hours: counted while the board is powered, kept in a wear-levelled EEPROM ring (see settings.c).
 * Up to 59 minutes are lost per power cycle. Not cleared by the factory reset. */
void hours_task(uint32_t now_ms);
uint32_t hours_get(void);
void hours_set(uint32_t hours); /* restore / correct (also lower values: then the ring is cleared first) */
/* Service countdown like the original (Reg 40/41): 9000 h, restarted when the filter reference is (re)learned
 * (initial calibration, or the first calibration after CMD_FILTER_CHANGED). 0 = due; never calibrated = full interval,
 * like the original. */
#define SERVICE_INTERVAL_H 9000u
uint16_t service_left_h(void);
void service_restart(void);

/* CO2 baseline block (co2.c), EE_CO2_MAX bytes at 0x0190 */
#define EE_CO2_MAX 0x60u
void co2_ee_read(void *d, uint8_t len);
void co2_ee_write(const void *d, uint8_t len);

/* Factory reset jumper stage, kept in EEPROM: 0 = none, 1 = settings were reset at the last power-up */
uint8_t frst_stage(void);
void frst_set_stage(uint8_t stage);

#endif
