/*
 * Backup versions in the storage partition (SPIFFS, /store). A new version is written only when a setting changes
 * (settings CRC of the unit or of the XIAO), never for measured values, operating hours or calibration results.
 * The last STORE_VERSIONS versions are kept (decision 17.11.2026: two; older ones as downloaded files).
 *
 * Format "p300-backup", member "version" (BACKUP_VERSION): raised when a member changes its meaning; a restore takes
 * this and older versions (with a conversion where needed) and refuses newer ones.
 *   1  first released format: avr.config (CFG_COUNT values), avr.programs, avr.cal (calibration data), ...
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define STORE_VERSIONS 2
#define BACKUP_VERSION 1

void store_init(void);
void store_task_start(void);           /* checks every 30 s whether a new version is due */
void store_settings_changed(void);     /* settings of the XIAO changed: new version at the next check */
/* the latest version holds the current settings of the unit (gateway: the data of the original is stored) */
bool store_current(void);

/* Complete backup document (JSON object). secrets: Wi-Fi and MQTT passwords. Caller frees. NULL on error. */
char *backup_build(bool secrets, size_t *len);
/* Applies a backup document (Wi-Fi, tokens, settings, unit). Returns NULL or an error text. A restart follows.
 * flags: RESTORE_* (device.h) */
const char *backup_restore(const char *json, size_t len, unsigned flags);

size_t store_list_json(char *buf, size_t max);  /* [{"seq":n,"size":..}, ...] newest first */
char *store_read(uint32_t seq, size_t *len);    /* caller frees */
uint32_t store_latest(void);                    /* 0 = none */

/* raw data of an original mainboard (read in gateway mode): part 0 = Reg 0-47, 1 = programs */
void store_save_original(uint8_t part, const uint8_t *data, size_t len);
bool store_load_original(uint8_t *regs48, uint8_t *prog120, bool *prog_ok);
