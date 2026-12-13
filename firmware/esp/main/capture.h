/*
 * Capture of the internal variables of an original mainboard (gateway mode only). Replaces the SCAN of the Teensy
 * adapter: the gateway reads the chosen blocks of the variable area (packed 0x0400 + 12 * i, 12 registers each,
 * lib/p300_gateway.h gw_scan) once per interval and this module appends each complete cycle to /store/capture.bin.
 *
 * Start at once or armed for the next calibration of the original (Reg 26 = 0x06 initial / 0x07 weekly): then the
 * capture starts with the calibration and ends CAPTURE_TAIL_S after it, or when the time limit is reached.
 * Download as text in the format of the Teensy log ("# <date time>" lines and "# R <addr> 12: <bytes>"), so that
 * tools/scan_werte.py of the notes reads it unchanged.
 */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define CAPTURE_MAX_BYTES (200u * 1024u) /* the storage partition also holds the backup versions */
#define CAPTURE_TAIL_S 120               /* recording after the end of a calibration */
#define CAPTURE_DEFAULT_MASK 0x0347u     /* Reg 0-47, set values/pressures, integrators, set/actual speeds, state */

void capture_start_task(void);

/* mask: bit i = block i (0/1 = Reg 0-47 always included); interval_s >= 1; minutes: limit (0 = until full or
 * stopped); on_calibration: arm and wait for the next calibration. Clears the previous capture.
 * Returns NULL or an error text. */
const char *capture_start(uint16_t mask, uint16_t interval_s, uint16_t minutes, bool on_calibration);
void capture_stop(void);
void capture_clear(void);

size_t capture_status_json(char *buf, size_t max);
/* text of the capture, piece by piece; out returns false to stop */
bool capture_text(bool (*out)(void *ctx, const char *s, size_t n), void *ctx);
