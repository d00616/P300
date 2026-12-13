/*
 * Check of the unit after a firmware update. The new firmware is on trial (update job in state UPD_PENDING,
 * ../../lib/update_job.h) until this check passed:
 *   1. Basic check, at most 5 min: the unit (AVR / original mainboard) answers with valid data for 60 s without a
 *      break and Wi-Fi is connected again. That is the whole test in gateway mode: the remote control cannot be
 *      checked, it is normally asleep and sends nothing.
 *   2. Calibration check (new mainboard, automatic update only): the automatic update runs in the hour before the
 *      weekly calibration. After the basic check this firmware starts a regular calibration itself and waits for the
 *      result. If it fails although the last calibration before the update was successful, the update is undone.
 *      If the calibration cannot run (frost), the setting "update_frost" decided before the update: postpone it, or
 *      install anyway without this check.
 * Undo: the update firmware loads the previous version again; the failed version is not installed automatically
 * again, only with the button of the web UI.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>

void selftest_start(void);                     /* from app_main, after everything else started */
/* before restarting into the update firmware; with_calibration: the calibration is part of the check */
void selftest_prepare(const char *new_version, bool with_calibration);
bool selftest_is_bad(const char *version);
void selftest_clear_bad(void);                 /* the user installs a blocked version again */
/* a rolled back version not yet reported by mail (notify.c) */
bool selftest_bad_unreported(char *version, size_t max);
void selftest_mark_reported(void);
size_t selftest_json(char *buf, size_t max);   /* {"phase":..,"result":..,"bad_version":..} */
